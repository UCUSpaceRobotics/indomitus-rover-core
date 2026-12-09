// CanBus lifecycle against a SocketCAN interface.
//
// main() moves the test into its own user + network namespace and creates
// vcan0 there, so no sudo or manual setup is needed and no real CAN interface
// (can0 etc.) is even visible to the tests. If the namespace can't be created
// (e.g. a container whose seccomp profile blocks unshare) or the kernel has no
// vcan module, the tests skip.
//
// The shutdown test is the reason this file exists: a silent bus is the normal
// state at deactivation (the motors have just been told to stop), and that is
// exactly the case where a receive loop that waits in a bare blocking read()
// never comes back.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include <fcntl.h>
#include <linux/if_link.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <sched.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <csignal>
#include <cstdio>

#include "indomitus_can/can_bus.hpp"

using indomitus_can::CanBus;
using namespace std::chrono_literals;

namespace {

constexpr const char* kIface = "vcan0";

/// Why vcan0 couldn't be set up; empty if it is ready.
std::string g_setup_error;

std::string test_interface() { return kIface; }

void add_attr(nlmsghdr & nh, size_t cap, unsigned short type, const void * data, size_t len)
{
    auto* rta = reinterpret_cast<rtattr*>(reinterpret_cast<char*>(&nh) + NLMSG_ALIGN(nh.nlmsg_len));
    rta->rta_type = type;
    rta->rta_len = RTA_LENGTH(len);
    if (NLMSG_ALIGN(nh.nlmsg_len) + RTA_ALIGN(rta->rta_len) > cap) {
        throw std::runtime_error("netlink request too long");
    }
    if (len) std::memcpy(RTA_DATA(rta), data, len);
    nh.nlmsg_len = NLMSG_ALIGN(nh.nlmsg_len) + RTA_ALIGN(rta->rta_len);
}

/// `ip link add vcan0 up type vcan` over rtnetlink.
std::string create_vcan()
{
    struct {
        nlmsghdr nh;
        ifinfomsg ifi;
        char attrs[256];
    } req{};
    req.nh.nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
    req.nh.nlmsg_type = RTM_NEWLINK;
    req.nh.nlmsg_flags = NLM_F_REQUEST | NLM_F_CREATE | NLM_F_EXCL | NLM_F_ACK;
    req.ifi.ifi_family = AF_UNSPEC;
    req.ifi.ifi_flags = IFF_UP;
    req.ifi.ifi_change = IFF_UP;

    add_attr(req.nh, sizeof(req), IFLA_IFNAME, kIface, std::strlen(kIface) + 1);
    auto* linkinfo = reinterpret_cast<rtattr*>(reinterpret_cast<char*>(&req) + req.nh.nlmsg_len);
    add_attr(req.nh, sizeof(req), IFLA_LINKINFO, nullptr, 0);
    add_attr(req.nh, sizeof(req), IFLA_INFO_KIND, "vcan", 4);
    linkinfo->rta_len = static_cast<unsigned short>(
        reinterpret_cast<char*>(&req) + req.nh.nlmsg_len - reinterpret_cast<char*>(linkinfo));

    const int fd = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_ROUTE);
    if (fd < 0) return std::string("netlink socket: ") + std::strerror(errno);

    std::string err;
    char buf[1024];
    if (::send(fd, &req, req.nh.nlmsg_len, 0) < 0) {
        err = std::string("netlink send: ") + std::strerror(errno);
    } else if (const ssize_t n = ::recv(fd, buf, sizeof(buf), 0); n < 0) {
        err = std::string("netlink recv: ") + std::strerror(errno);
    } else {
        const auto* ack = reinterpret_cast<const nlmsghdr*>(buf);
        const auto* e = static_cast<const nlmsgerr*>(NLMSG_DATA(ack));
        if (ack->nlmsg_type == NLMSG_ERROR && e->error != 0) {
            err = std::string("creating vcan0: ") + std::strerror(-e->error);
        }
    }
    ::close(fd);
    return err;
}

/// creates netns in linux for vcan0 tests
std::string setup_private_vcan()
{
    if (unshare(CLONE_NEWUSER | CLONE_NEWNET) != 0) {
        const std::string userns_err = std::strerror(errno);
        if (unshare(CLONE_NEWNET) != 0) {
            return "unshare: " + userns_err + " (user+net), " + std::strerror(errno) + " (net)";
        }
    }
    return create_vcan();
}

std::unique_ptr<CanBus> make_bus()
{
    return std::make_unique<CanBus>(
        rclcpp::get_logger("test_can_bus"),
        std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME));
}

}  // namespace

class CanBusTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        if (!g_setup_error.empty()) {
            GTEST_SKIP() << "no private vcan0: " << g_setup_error;
        }
        bus_ = make_bus();
        if (!bus_->open(test_interface())) {
            GTEST_SKIP() << "no CAN interface '" << test_interface() << "' available";
        }
    }

    std::unique_ptr<CanBus> bus_;
};

TEST_F(CanBusTest, StopRxReturnsOnASilentBus) {
    std::atomic<int> frames{0};
    bus_->start_rx([&frames](const struct can_frame &) { ++frames; });

    // Nothing is transmitting, so the RX thread is parked with no traffic to
    // wake it. A stop that depends on the next frame arriving never returns.
    std::promise<void> stopped;
    auto done = stopped.get_future();

    CanBus* raw = bus_.get();
    std::thread stopper([raw, &stopped]() {
        raw->stop_rx();
        stopped.set_value();
    });

    const bool finished = done.wait_for(2s) == std::future_status::ready;
    if (finished) {
        stopper.join();
    } else {
        // The thread is wedged inside stop_rx(). Detach it and deliberately
        // leak the bus so the process can still report the failure instead of
        // hanging the whole test run or crashing on a freed object.
        stopper.detach();
        bus_.release();
    }

    ASSERT_TRUE(finished) << "stop_rx() blocked with no CAN traffic to unblock it";
    EXPECT_EQ(frames.load(), 0);
}

TEST_F(CanBusTest, CloseWithoutStopRxIsSafe) {
    bus_->start_rx([](const struct can_frame &) {});

    std::promise<void> closed;
    auto done = closed.get_future();

    CanBus* raw = bus_.get();
    std::thread closer([raw, &closed]() {
        raw->close();          // must stop the RX thread itself
        closed.set_value();
    });

    const bool finished = done.wait_for(2s) == std::future_status::ready;
    if (finished) {
        closer.join();
    } else {
        closer.detach();
        bus_.release();
    }

    ASSERT_TRUE(finished) << "close() blocked waiting for the RX thread";
    EXPECT_FALSE(bus_->is_open());
}

TEST_F(CanBusTest, RepeatedOpenCloseCycles) {
    // A hardware component gets activated and deactivated repeatedly over a
    // session; each cycle must leave the object usable, not leak a thread and
    // not terminate on a re-started RX thread.
    bus_->close();

    for (int i = 0; i < 5; ++i) {
        ASSERT_TRUE(bus_->open(test_interface())) << "cycle " << i;
        EXPECT_TRUE(bus_->is_open());
        bus_->start_rx([](const struct can_frame &) {});
        bus_->close();
        EXPECT_FALSE(bus_->is_open());
    }
}

TEST_F(CanBusTest, StopRxIsIdempotent) {
    bus_->start_rx([](const struct can_frame &) {});
    bus_->stop_rx();
    bus_->stop_rx();   // no thread left to join, no eventfd left to write
    SUCCEED();
}

TEST_F(CanBusTest, SendOnAClosedBusReportsBusDownRatherThanCrashing) {
    bus_->close();

    const uint8_t payload[1] = {0xAE};
    EXPECT_EQ(bus_->send(0x0B, payload, 1), CanBus::SendResult::BUS_DOWN);
}

TEST_F(CanBusTest, SendSucceedsOnAnOpenBus) {
    const uint8_t payload[1] = {0xAE};
    EXPECT_EQ(bus_->send(0x0B, payload, 1), CanBus::SendResult::OK);
    EXPECT_EQ(bus_->tx_dropped(), 0);
}

TEST_F(CanBusTest, LoopbackFramesReachTheCallback) {
    // Two sockets on the same vcan0: what one sends, the other receives. This
    // is also the only cheap check that the non-blocking RX path actually
    // drains the queue rather than waiting for a second wakeup per frame.
    auto sender = make_bus();
    ASSERT_TRUE(sender->open(test_interface()));

    std::atomic<int> received{0};
    bus_->start_rx([&received](const struct can_frame &) { ++received; });

    constexpr int kFrames = 10;
    const uint8_t payload[1] = {0xAE};
    for (int i = 0; i < kFrames; ++i) {
        ASSERT_EQ(sender->send(0x0B, payload, 1), CanBus::SendResult::OK);
    }

    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (received.load() < kFrames && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(10ms);
    }

    bus_->stop_rx();
    sender->close();

    EXPECT_EQ(received.load(), kFrames);
}

int main(int argc, char** argv)
{
    // netns requires one-threaded program, so we create it using fork
    const pid_t child = fork();
    if (child < 0) {
        std::perror("fork");
        return 1;
    }
    if (child == 0) {
        prctl(PR_SET_PDEATHSIG, SIGKILL);   // don't outlive a killed test run
        g_setup_error = setup_private_vcan();
        if (!g_setup_error.empty()) {
            // Humble's gtest (1.10) doesn't print GTEST_SKIP() messages
            std::fprintf(stderr, "[test_can_bus] skipping, no private vcan0: %s\n", g_setup_error.c_str());
        }
        ::testing::InitGoogleTest(&argc, argv);
        return RUN_ALL_TESTS();
    }

    int status = 0;
    while (waitpid(child, &status, 0) < 0 && errno == EINTR) {}
    return WIFEXITED(status) ? WEXITSTATUS(status) : 1;
}
