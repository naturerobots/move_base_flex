/*
 *  Copyright 2018, Sebastian Pütz
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *
 *  3. Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *  abstract_action.h
 *
 *  author: Sebastian Pütz <spuetz@uni-osnabrueck.de>
 *
 */

#ifndef MBF_ABSTRACT_NAV__ABSTRACT_ACTION_BASE_HPP_
#define MBF_ABSTRACT_NAV__ABSTRACT_ACTION_BASE_HPP_

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <functional>

#include <memory>
#include <string>
#include <array>
#include <map>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <mbf_utility/robot_information.hpp>

#include "mbf_abstract_nav/abstract_execution_base.hpp"

namespace mbf_abstract_nav
{

/**
 * Base class for managing multiple concurrent executions.
 *
 * @tparam Action an actionlib-compatible action
 * @tparam Execution a class implementing the AbstractExecutionBase
 *
 * Place the implementation specific code into AbstractActionBase::runImpl.
 * Also it is required, that you define MyExecution::Ptr as a shared pointer
 * for your execution.
 *
 */
template<typename Action, typename Execution>
class AbstractActionBase
{
public:
  typedef std::shared_ptr<AbstractActionBase> Ptr;
  typedef typename rclcpp_action::ServerGoalHandle<Action> GoalHandle;
  typedef typename std::shared_ptr<GoalHandle> GoalHandlePtr;

  /// @brief POD holding info for one execution
  struct ConcurrencySlot
  {
    ConcurrencySlot()
    : in_use(false) {}
    typename Execution::Ptr execution; ///< the running execution; only changed by the worker
    typename Execution::Ptr next_execution; ///< handed over by start() together with goal_handle
    std::thread thread; ///< Owned pointer to a thread
    GoalHandlePtr goal_handle;
    std::atomic<bool> in_use; ///< true while the worker handles a goal; written by the worker under mutex
    std::atomic<bool> retrigger = true; 
    std::atomic<bool> running_allowed_ = false; 
    bool shutdown = false; ///< guarded by mutex; once set, start() rejects and only shutdown() touches thread
    std::condition_variable cv_work_pending;
    std::mutex mutex;

    /**
     * @brief Cancels the execution of the goal currently handled by the worker, if any.
     * @param lock true: lock mutex here; false: the caller already holds mutex
     */
    void cancelCurrentGoal(bool lock)
    {
      std::unique_lock<std::mutex> guard(mutex, std::defer_lock);
      if (lock) 
      {
        guard.lock();
      }

      if (in_use) 
      {
        // TODO: cancel over action but check before goal belongs to slot really
        // and if it is still done
        execution->cancel();
      }
    }

    /**
     * @brief Whether start() handed over a new goal that is not taken over yet.
     * Lock-free hint only: takeOverNewPlan() checks again under mutex.
     */
    bool goalChanged() const
    {
      return retrigger;
    }

    /**
     * @brief Takes over the newest goal handed over by start() while the running execution continues.
     * @return the new goal handle; nullptr if there is none, on preemption or on shutdown
     */
    GoalHandlePtr takeOverNewPlan()
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!retrigger || !running_allowed_)
      {
        return nullptr;
      }
      retrigger = false;
      next_execution.reset();  // not needed, the running execution continues
      return goal_handle;
    }

    /**
     * @brief Marks the slot as shutting down and wakes up / preempts the worker.
     * Afterwards start() rejects new goals and the worker leaves run().
     */
    void requestShutdown()
    {
      std::lock_guard<std::mutex> lock(mutex);
      shutdown = true;
      running_allowed_ = false;  // a running goal leaves runImpl
      cv_work_pending.notify_one();
    }

    /**
     * @brief Blocks until the worker thread has finished.
     * Call only after requestShutdown(); without lock, since start() never touches thread once shutdown is set.
     */
    void waitForShutdown()
    {
      if (thread.joinable())
      {
        thread.join();
      }
    }
  };

protected:
  // not part of the public interface
  // one slot per possible concurrency_slot value (uint8_t); a slot is in use once its worker thread exists
  typedef std::array<ConcurrencySlot, 256> ConcurrencySlots;

public:
  /**
   * @brief Construct a new AbstractActionBase
   *
   * @param name name of the AbstractActionBase
   * @param robot_info robot information
   */
  AbstractActionBase(
    const rclcpp::Node::SharedPtr & node,
    const std::string & name,
    const mbf_utility::RobotInformation::ConstPtr & robot_info
  )
  : node_(node), name_(name), robot_info_(robot_info) {}

  virtual ~AbstractActionBase()
  {
    // cleanup threads used on executions
    // note: cannot call cancelAll, since our mutex is not recursive
    // std::lock_guard<std::mutex> guard(slot_map_mtx_);
    // for (ConcurrencySlot & concurrency_slot : concurrency_slots_) {
    //   if (!concurrency_slot.thread_ptr) {
    //     continue;  // never used
    //   }
    //   // cancel and join all spawned threads.
    //   concurrency_slot.execution->cancel();
    //   if (concurrency_slot.thread_ptr->joinable()) {
    //     concurrency_slot.thread_ptr->join();
    //   }
    //   // if the respective goal_handle is active, communicate that the goal was aborted to the client
    //   if (concurrency_slot.goal_handle && concurrency_slot.goal_handle->is_active()) {
    //     typename Action::Result::SharedPtr result = std::make_shared<typename Action::Result>();
    //     try {
    //       concurrency_slot.goal_handle->abort(result);
    //     } catch (const std::exception & ex) {
    //       // Expected if the ROS context is already shut down (e.g. Ctrl+C); the client cannot be informed anymore.
    //       RCLCPP_DEBUG_STREAM(
    //         rclcpp::get_logger(name_), "Could not abort the active goal on destruction: " << ex.what());
    //     }
    //   }
    //   // delete
    //   delete concurrency_slot.thread_ptr;
    // }
  }

  virtual void start(
    const GoalHandlePtr & goal_handle,
    typename Execution::Ptr execution_ptr
  )
  {
    if(goal_handle->is_canceling()) 
    {
      goal_handle->canceled(std::make_shared<typename Action::Result>());
      RCLCPP_INFO(node_->get_logger(), "Goal canceled before execution started.");
      return;
    }

    // get slot id which client requested
    const uint8_t slot_id = goal_handle->get_goal()->concurrency_slot;

    // get requested slot and try to process request
    ConcurrencySlot & slot = concurrency_slots_[slot_id];

    // very short block if the worker thread is done with its goal
    std::unique_lock<std::mutex> lock(slot.mutex);

    // if shutdown requested, the slot will not be used anymore
    if (slot.shutdown) 
    {
      lock.unlock();  // no ROS calls under the slot mutex
      goal_handle->abort(std::make_shared<typename Action::Result>());
      RCLCPP_WARN_STREAM(rclcpp::get_logger(name_), "\"" << name_ << "\" is shutting down, goal rejected.");
      return;
    }

    // a goal handed over before but not taken over by the worker yet gets replaced;
    // it would never be completed otherwise (goal_handle is null before the first goal)
    GoalHandlePtr replaced_goal;
    if (slot.retrigger && slot.goal_handle)
    {
      replaced_goal = slot.goal_handle;
    }

    // hand over the new goal and wake up the worker; a running goal gets preempted,
    // unless its execution can continue with the new goal
    slot.goal_handle = goal_handle;
    slot.next_execution = execution_ptr;
    slot.retrigger = true;
    slot.running_allowed_ = !slot.in_use || canContinueWith(*goal_handle->get_goal(), *slot.execution);
    slot.cv_work_pending.notify_one();

    // if no thread running than spawn
    if(!slot.thread.joinable())
    {
      slot.thread = std::thread(&AbstractActionBase::run, this, std::ref(slot));
    }

    lock.unlock();  // no ROS calls under the slot mutex
    if (replaced_goal)
    {
      replaced_goal->abort(std::make_shared<typename Action::Result>());
      RCLCPP_WARN_STREAM(
        rclcpp::get_logger(name_), "\"" << name_ << "\": pending goal replaced by a new goal before it started.");
    }
  }

  virtual void cancel(GoalHandlePtr goal_handle)
  {
    const uint8_t slot_id = goal_handle->get_goal()->concurrency_slot;
    concurrency_slots_[slot_id].cancelCurrentGoal(true);
  }

  /**
   * @brief Handles one goal until it is completed.
   * @param slot the slot of the goal; slot.running_allowed_ is set to false by start() if a new goal
   *             for the same slot arrived (preemption) and by shutdown()
   */
  virtual void runImpl(
    const GoalHandlePtr & goal_handle, Execution & execution,
    ConcurrencySlot & slot) {}

  virtual void run(ConcurrencySlot & slot)
  {
    while(true) 
    {
      // once spawned, the thread sleeps unitl new request or shutdown 
      const auto [current_goal_handle, current_execution] = waitForNextGoal(slot);
      
      if(!current_goal_handle)
      {
        abortPendingGoalOnShutdown(slot);
        return;
      }

      current_execution->preRun();
      runImpl(current_goal_handle, *current_execution, slot);
      RCLCPP_DEBUG_STREAM(
        rclcpp::get_logger(name_),
        "Finished action \"" << name_ << "\" run method, waiting for execution thread to finish.");
      current_execution->join();
      current_execution->postRun();
    }
  }

  virtual void cancelAll()
  {
    RCLCPP_INFO_STREAM(rclcpp::get_logger(name_), "Cancel all goals for \"" << name_ << "\".");
    for (ConcurrencySlot & slot : concurrency_slots_) {
      slot.cancelCurrentGoal(true);
    }
  }

  void shutdown()
  {
    // 1. under the slot mutex: block start() and wake up / preempt the worker
    for(ConcurrencySlot & slot : concurrency_slots_) 
    {
      slot.requestShutdown();
    }
    // 2. without lock: start() never touches slot.thread once shutdown is set
    for(ConcurrencySlot & slot : concurrency_slots_)
    {
      slot.waitForShutdown();
    }
  }

protected:
  /**
   * @brief Whether the running execution can continue with the new goal instead of being preempted.
   * Called by start() under the slot mutex.
   */
  virtual bool canContinueWith(
    const typename Action::Goal & new_goal, const Execution & running_execution) const
  {
    return false;
  }

  /**
   * @brief Aborts a goal handed over by start() but not taken over by the worker anymore.
   * The last handled goal is already terminal and skipped by is_active().
   * Call only from the worker after shutdown: no lock needed, since start() never writes the slot once shutdown is set.
   */
  void abortPendingGoalOnShutdown(ConcurrencySlot & slot)
  {
    if (slot.goal_handle && slot.goal_handle->is_active())
    {
      try
      {
        slot.goal_handle->abort(std::make_shared<typename Action::Result>());
        RCLCPP_WARN_STREAM(
          rclcpp::get_logger(name_), "\"" << name_ << "\" is shutting down, pending goal aborted.");
      }
      catch (const std::exception & ex)
      {
        // Expected if the ROS context is already shut down (e.g. Ctrl+C); the client cannot be informed anymore.
        RCLCPP_DEBUG_STREAM(
          rclcpp::get_logger(name_), "Could not abort the pending goal on shutdown: " << ex.what());
      }
    }
  }

  /**
   * @brief Blocks until start() handed over a new goal for this slot and takes it over.
   * @return the goal handle and the execution of the new goal
   */
  std::pair<GoalHandlePtr, typename Execution::Ptr> waitForNextGoal(ConcurrencySlot & slot)
  {
    // we sleep until start() hands over the next goal
    std::unique_lock<std::mutex> lock(slot.mutex);
    slot.in_use = false;
    slot.cv_work_pending.wait(lock, [&slot] {return slot.retrigger.load() || slot.shutdown;});
    
    if (slot.shutdown) 
    {
      return {nullptr, nullptr};
    }

    // take the goal over; from now on start() treats a new goal as preemption
    slot.retrigger = false;
    slot.in_use = true;
    slot.running_allowed_ = true;
    slot.execution = std::move(slot.next_execution);
    return {slot.goal_handle, slot.execution};
  }

  rclcpp::Node::SharedPtr node_;
  const std::string name_;
  mbf_utility::RobotInformation::ConstPtr robot_info_;

  ConcurrencySlots concurrency_slots_;
};

}

#endif /* MBF_ABSTRACT_NAV__ABSTRACT_ACTION_BASE_HPP_ */
