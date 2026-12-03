#pragma once

#include <stdexcept>
#include <utility>

#include <boost/function.hpp>
#include <boost/make_shared.hpp>
#include <ros/callback_queue_interface.h>
#include <ros/message_event.h>

#include "px4_multirotor_controller/ros_time_conversion.h"

namespace px4_multirotor_controller {

// roscpp stamps MessageEvent in ROS time. Capture its steady-clock counterpart
// when roscpp schedules delivery, before the single owner queue can be delayed.
// Keep the original owner ID and ready/retry semantics for unsubscribe and shutdown.
class SensorReceiptQueue final : public ros::CallbackQueueInterface {
   public:
    explicit SensorReceiptQueue(ros::CallbackQueueInterface& owner) : owner_(owner) {}

    struct Receipt {
        Time domain;
        Time liveness;
    };

    static Receipt receipt(const ros::Time& message_time) {
        const Time domain = toCoreTime(message_time);
        if (ros::Time::isSimTime()) return {domain, domain};
        // All sensor subscriptions use this queue. Never invent a new lease at dispatch.
        if (!current_) throw std::logic_error("sensor callback without transport receipt");
        const uint64_t queued = current_->domain.toNSec(), observed = domain.toNSec();
        const uint64_t lag = queued > observed ? queued - observed : 0;
        const uint64_t steady = current_->liveness.toNSec();
        // A full ROS subscription queue can replace an old message in an existing
        // callback slot. The older slot is a conservative bound even across wall steps.
        return {domain, Time().fromNSec(lag < steady ? steady - lag : 1)};
    }

    void addCallback(const ros::CallbackInterfacePtr& callback, uint64_t owner_id) override {
        // Take steady first. Preemption between clock reads must only increase
        // the conservative age. Simulated receipts use the ROS event directly.
        const Time steady = rosLivenessTime(Time{});
        const Time domain = toCoreTime(ros::Time::now());
        owner_.addCallback(boost::make_shared<Delivery>(callback, Receipt{domain, steady}), owner_id);
    }
    void removeByID(uint64_t owner_id) override { owner_.removeByID(owner_id); }

   private:
    inline static thread_local const Receipt* current_{nullptr};
    class Delivery final : public ros::CallbackInterface {
       public:
        Delivery(ros::CallbackInterfacePtr callback, Receipt receipt)
            : callback_(std::move(callback)), receipt_(receipt) {}
        bool ready() override { return callback_->ready(); }
        CallResult call() override {
            struct Restore {
                const Receipt* previous;
                ~Restore() { current_ = previous; }
            } restore{current_};
            current_ = &receipt_;
            return callback_->call();
        }
       private:
        ros::CallbackInterfacePtr callback_;
        Receipt receipt_;
    };
    ros::CallbackQueueInterface& owner_;
};

template <typename M>
using SensorEvent = const ros::MessageEvent<const M>&;

// Explicit signature also selects the MessageEvent overload of message_filters.
template <typename M, typename F>
boost::function<void(SensorEvent<M>)> withRosReceipt(F callback) {
    return [callback](SensorEvent<M> event) {
        callback(event.getConstMessage(), SensorReceiptQueue::receipt(event.getReceiptTime()));
    };
}

}  // namespace px4_multirotor_controller
