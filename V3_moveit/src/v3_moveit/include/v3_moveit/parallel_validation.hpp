#pragma once
#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>

namespace v3_moveit {
// One persistent worker, plus the caller. Both jobs finish before run returns
// (also on failure), so a caller's scene lock and samples cannot outlive it.
// run is deliberately single-caller, like FixedServoNode's executor.
class ParallelValidation {
 public:
  ParallelValidation():worker_([this]{work();}){}
  ~ParallelValidation(){
    {std::lock_guard<std::mutex> lock(mutex_);quit_=true;}
    wake_.notify_one();worker_.join();
  }
  ParallelValidation(const ParallelValidation&)=delete;
  ParallelValidation& operator=(const ParallelValidation&)=delete;
  void run(std::function<void()> background,const std::function<void()>& foreground){
    {
      std::lock_guard<std::mutex> lock(mutex_);
      job_=std::move(background);worker_error_=nullptr;pending_=true;
    }
    wake_.notify_one();
    std::exception_ptr caller_error;
    try{foreground();}catch(...){caller_error=std::current_exception();}
    std::exception_ptr worker_error;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      done_.wait(lock,[this]{return !pending_;});worker_error=worker_error_;
    }
    if(caller_error)std::rethrow_exception(caller_error);
    if(worker_error)std::rethrow_exception(worker_error);
  }
 private:
  void work(){
    std::unique_lock<std::mutex> lock(mutex_);
    while(true){
      wake_.wait(lock,[this]{return pending_||quit_;});
      if(quit_)return;
      auto job=std::move(job_);lock.unlock();
      std::exception_ptr error;
      try{job();}catch(...){error=std::current_exception();}
      // Release all references captured by a job before notifying its caller.
      job={};lock.lock();worker_error_=error;pending_=false;done_.notify_one();
    }
  }
  std::mutex mutex_;std::condition_variable wake_,done_;
  std::function<void()> job_;std::exception_ptr worker_error_;
  bool pending_{false},quit_{false};std::thread worker_;
};
}
