// SPDX-License-Identifier: MIT
#include <Elite/PrimaryPortInterface.hpp>
#include <boost/asio.hpp>
#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <future>

using boost::asio::ip::tcp;
using namespace std::chrono_literals;

TEST(PrimaryPortReconnectTest, ReceivesMessagesAfterBodyTimeout) {
    boost::asio::io_context context;
    tcp::acceptor listener(context, tcp::endpoint(boost::asio::ip::address_v4::loopback(), 0));
    const auto endpoint = listener.local_endpoint();

    std::promise<std::uint64_t> received_timestamp;
    auto received = received_timestamp.get_future();
    ELITE::PrimaryPortInterface primary;
    primary.registerRobotExceptionCallback([&](const ELITE::RobotExceptionSharedPtr& event) {
        if (event->getType() == ELITE::RobotException::Type::SCRIPT_RUNTIME) {
            received_timestamp.set_value(event->getTimestamp());
        }
    });

    ASSERT_TRUE(primary.connect(endpoint.address().to_string(), endpoint.port()));
    auto first_connection = listener.accept();
    const std::array<std::uint8_t, 24> message = {
        0, 0, 0, 24, 20,          // Length and robot message type
        0, 0, 0, 0, 0, 0, 0, 1,  // Timestamp
        104, 10,                  // Controller source and script runtime message type
        0, 0, 0, 2,               // Line
        0, 0, 0, 3,               // Column
        'x',
    };

    // Leave the first connection open with the rest of its frame still pending.
    boost::asio::write(first_connection, boost::asio::buffer(message.data(), 8));
    auto reconnect = listener.async_accept(boost::asio::use_future);
    context.run_for(5s);
    ASSERT_EQ(reconnect.wait_for(0s), std::future_status::ready);

    auto second_connection = reconnect.get();
    boost::asio::write(second_connection, boost::asio::buffer(message));
    ASSERT_EQ(received.wait_for(5s), std::future_status::ready);
    EXPECT_EQ(received.get(), 1u);

    primary.disconnect();
    EXPECT_TRUE(primary.getLocalIP().empty());
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
