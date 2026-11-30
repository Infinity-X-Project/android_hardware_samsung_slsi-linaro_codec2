/*
 *
 * Copyright 2018 Samsung Electronics S.LSI Co. LTD
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#ifndef EXYNOS_THREAD_POOL_H
#define EXYNOS_THREAD_POOL_H

#include <memory>
#include <thread>
#include <vector>

#include <mutex>
#include <list>
#include <condition_variable>

#include <future>
#include <functional>
#include <stdexcept>
#include <chrono>
#include <string>
#include <utility>

#include "ExynosDef.h"

// #define THREAD_POOL_LOG_ON
#include "ExynosLog.h"

#ifdef THREAD_POOL_LOG_ON
#define LOG_ONOFF false
#else
#define LOG_ONOFF true
#endif

#define MAX_FUTURE_TIMEOUT_MS    0 // ms

class ExynosThreadPool : public ExynosLog {
public:
    inline ExynosThreadPool(size_t num = 1, std::string name = "ExynosThreadPool") : ExynosThreadPool(false, num, name) {
    }

    inline ExynosThreadPool(bool useSession = false, size_t num = 1, std::string name = "ExynosThreadPool") : ExynosLog(name + "-ThreadPool"),
            mState(std::make_shared<WorkerState>(useSession)) {
        mbLogOff = LOG_ONOFF;
        auto state = mState;
        for (size_t i = 0; i < num; ++i) {
            mThreads.emplace_back([state]() {
                std::unique_lock<std::mutex> lock(state->mutex);
                for (;;) {
                    auto next = state->tasks.end();
                    state->condition.wait(lock, [&]() {
                        if (state->exit)
                            return true;
                        next = state->tasks.begin();
                        if (state->sessionMode) {
                            const auto current = state->session->getCur();
                            while (next != state->tasks.end() && (*next)->mSession != current)
                                ++next;
                        }
                        return next != state->tasks.end();
                    });
                    if (state->exit)
                        break;
                    auto task = std::move(*next);
                    state->tasks.erase(next);
                    lock.unlock();
                    {
                        auto fn = std::move(task->mFn);
                        fn(false);
                    }
                    /* The task and its notification may release the last pool owner. */
                    task.reset();
                    lock.lock();
                }
            });
        }
    }

    inline ~ExynosThreadPool() {
        stop();
    }

    inline void flush() {
        auto state = mState;
        std::list<std::shared_ptr<TASK_PACKAGE>> discarded;
        {
            std::lock_guard<std::mutex> lock(state->mutex);
            discarded.swap(state->tasks);
        }
        cancelTasks(discarded);
    }

    inline void stop() {
        auto state = mState;
        std::list<std::shared_ptr<TASK_PACKAGE>> discarded;
        std::vector<std::thread> threads;
        bool worker = false;
        {
            std::lock_guard<std::mutex> lock(state->mutex);
            state->exit = true;
            discarded.swap(state->tasks);
            for (const auto &thread : mThreads)
                worker |= thread.get_id() == std::this_thread::get_id();
            threads.swap(mThreads);
        }
        state->condition.notify_all();
        cancelTasks(discarded);
        for (auto &thread : threads) {
            if (!thread.joinable())
                continue;
            /* A worker must never wait on other tasks which may wait on it.
             * Detached workers retain WorkerState until they return. */
            if (worker)
                thread.detach();
            else
                thread.join();
        }
    }

    template<class F, class... Args>
    decltype(auto) post(F &&f, Args&&... args);

    template<class F, class... Args>
    decltype(auto) post(F &&f, std::function<void()> notify, Args&&... args);

    template<class F, class... Args>
    decltype(auto) post(std::string name, F &&f, Args&&... args);

    template<class F, class... Args>
    decltype(auto) post(std::string name, F &&f, std::function<void()> notify, Args&&... args);

    template<class F, class... Args>
    decltype(auto) postToCurSession(F &&f, Args&&... args);

    template<class F, class... Args>
    decltype(auto) postToCurSession(std::string name, F &&f, Args&&... args);

    template<class F, class... Args>
    bool toss(F &&f, Args&&... args);

    template<class F, class... Args>
    bool toss(F &&f, std::function<void()> notify, Args&&... args);

    template<class F, class... Args>
    bool toss(std::string name, F &&f, Args&&... args);

    template<class F, class... Args>
    bool toss(std::string name, F &&f, std::function<void()> notify, Args&&... args);

    template<class F, class... Args>
    bool tossToCurSession(F &&f, Args&&... args);

    template<class F, class... Args>
    bool tossToCurSession(std::string name, F &&f, Args&&... args);

    inline void incNextSession() {
        std::lock_guard<std::mutex> lock(mState->mutex);
        if (mState->sessionMode)
            mState->session->incNext();
    }

    inline void incCurSession() {
        {
            std::lock_guard<std::mutex> lock(mState->mutex);
            if (mState->sessionMode)
                mState->session->incCur();
        }
        mState->condition.notify_all();
    }

    inline uint64_t getCurSession() {
        return mState->sessionMode ? mState->session->getCur() : 0;
    }

    inline void clearSession() {
        {
            std::lock_guard<std::mutex> lock(mState->mutex);
            if (mState->sessionMode)
                mState->session->clear();
        }
        mState->condition.notify_all();
    }

    void setObjName(std::string name) {
        mObjName = name + "-ThreadPool";
    }

private:
    class TASK_PACKAGE {
    public:
        TASK_PACKAGE(std::function<void(bool)> fn, std::shared_ptr<std::string> name) : mFn(std::move(fn)), mName(name) {
            mSession = 0;
        }

        std::function<void(bool)> mFn;
        std::shared_ptr<std::string> mName;
        uint64_t mSession;
    };

    std::shared_ptr<TASK_PACKAGE> makeTaskPackge(std::function<void(bool)> wrappedTask,
                                                 std::function<void()> notify, std::string name) {
        std::shared_ptr<TASK_PACKAGE> deliverTask = nullptr;

        if (notify == nullptr) {
            deliverTask = std::shared_ptr<TASK_PACKAGE>(new ExynosThreadPool::TASK_PACKAGE(std::move(wrappedTask),
                                                        std::make_shared<std::string>(name)));
        } else {
            auto delfunc = [notify](ExynosThreadPool::TASK_PACKAGE *p) {
                                if (notify != nullptr) {
                                    notify();
                                }

                                delete(p);
                           };

            deliverTask = std::shared_ptr<TASK_PACKAGE>(new ExynosThreadPool::TASK_PACKAGE(std::move(wrappedTask),
                                                        std::make_shared<std::string>(name)), std::move(delfunc));
        }

        return deliverTask;
    }

    bool pushTaskPackge(std::shared_ptr<TASK_PACKAGE> deliverTask, uint64_t session) {
        auto state = mState;
        {
            std::lock_guard<std::mutex> lock(state->mutex);
            if (state->exit)
                return false;
            if (state->sessionMode)
                deliverTask->mSession = session;
            state->tasks.push_back(std::move(deliverTask));
        }
        state->condition.notify_one();
        return true;
    }

    static void cancelTasks(std::list<std::shared_ptr<TASK_PACKAGE>> &tasks) {
        for (auto &task : tasks) {
            if (task) {
                auto fn = std::move(task->mFn);
                fn(true);
            }
        }
        tasks.clear();
    }

    class SessionNumber {
    public:
        SessionNumber() : mCurSession(0), mNextSession(0) {
        }

        ~SessionNumber() = default;

        void incCur() {
            std::lock_guard<std::mutex> lock(mMutex);

            mCurSession++;
            return;
        }

        void incNext() {
            std::lock_guard<std::mutex> lock(mMutex);

            mNextSession++;
            return;
        }

        uint64_t getCur() {
            std::lock_guard<std::mutex> lock(mMutex);

            return mCurSession;
        }

        uint64_t getNext() {
            std::lock_guard<std::mutex> lock(mMutex);

            return mNextSession;
        }

        void clear() {
            std::lock_guard<std::mutex> lock(mMutex);

            mCurSession = 0;
            mNextSession = 0;
            return;
        }

    private:
        std::mutex mMutex;
        uint64_t mCurSession;
        uint64_t mNextSession;
    };

    template<class F, class... Args>
    decltype(auto) postToSession(uint64_t session, std::string name, F &&f,
                                    std::function<void()> notify, Args&&... args);

    template<class F, class... Args>
    bool tossToSession(uint64_t session, std::string name, F &&f,
                                    std::function<void()> notify, Args&&... args);

    struct WorkerState {
        explicit WorkerState(bool mode) : sessionMode(mode) {}
        bool exit = false;
        const bool sessionMode;
        std::mutex mutex;
        std::condition_variable condition;
        std::list<std::shared_ptr<TASK_PACKAGE>> tasks;
        std::shared_ptr<SessionNumber> session = std::make_shared<SessionNumber>();
    };

    const std::shared_ptr<WorkerState> mState;
    std::vector<std::thread> mThreads;
};

template<class F, class... Args>
decltype(auto) ExynosThreadPool::post(F &&f, Args&&... args) {
    std::string name = "unnamed";
    std::function<void()> notify = nullptr;

    return post(name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
decltype(auto) ExynosThreadPool::post(F &&f, std::function<void()> notify, Args&&... args) {
    std::string name = "unnamed";
    return post(name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
decltype(auto) ExynosThreadPool::post(std::string name, F &&f, Args&&... args) {
    std::function<void()> notify = nullptr;

    return postToSession(mState->session->getNext(), name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
decltype(auto) ExynosThreadPool::post(std::string name, F &&f, std::function<void()> notify, Args&&... args) {
    return postToSession(mState->session->getNext(), name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
decltype(auto) ExynosThreadPool::postToCurSession(F &&f, Args&&... args) {
    std::string name = "unnamed";
    std::function<void()> notify = nullptr;

    return postToSession(mState->session->getCur(), name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
decltype(auto) ExynosThreadPool::postToCurSession(std::string name, F &&f, Args&&... args) {
    std::function<void()> notify = nullptr;

    return postToSession(mState->session->getCur(), name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
bool ExynosThreadPool::toss(F &&f, Args&&... args) {
    std::string name = "unnamed";
    std::function<void()> notify = nullptr;

    return toss(name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
bool ExynosThreadPool::toss(F &&f, std::function<void()> notify, Args&&... args) {
    std::string name = "unnamed";
    return toss(name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
bool ExynosThreadPool::toss(std::string name, F &&f, Args&&... args) {
    std::function<void()> notify = nullptr;

    return tossToSession(mState->session->getNext(), name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
bool ExynosThreadPool::toss(std::string name, F &&f, std::function<void()> notify, Args&&... args) {
    return tossToSession(mState->session->getNext(), name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
bool ExynosThreadPool::tossToCurSession(F &&f, Args&&... args) {
    std::string name = "unnamed";
    std::function<void()> notify = nullptr;

    return tossToSession(mState->session->getCur(), name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
bool ExynosThreadPool::tossToCurSession(std::string name, F &&f, Args&&... args) {
    std::function<void()> notify = nullptr;

    return tossToSession(mState->session->getCur(), name, std::forward<F>(f), std::move(notify), std::forward<Args>(args)...);
}

template<class F, class... Args>
decltype(auto) ExynosThreadPool::postToSession(
    uint64_t session,
    std::string name,
    F &&f,
    std::function<void()> notify,
    Args&&... args) {
    ExynosLogFunctionTraceWithInfo(name.c_str());

    using __type_of_return = std::invoke_result_t<F, Args...>;

#ifdef USE_C2A_VERSION
    auto mainTask = std::make_shared<std::packaged_task<__type_of_return(bool)>>(
                            [f = std::forward<F>(f), ... args = std::forward<Args>(args)](bool bCancel) mutable -> __type_of_return {
                               if (bCancel)  /* discard this work */
                                   return __type_of_return(0);

                                return f(args ...);  /* run */
                        });
#else
    auto mainTask = std::make_shared<std::packaged_task<__type_of_return(bool)>>(
                            [f = std::forward<F>(f), args = std::make_tuple(std::forward<Args>(args) ...)](bool bCancel) mutable -> __type_of_return {
                               if (bCancel)  /* discard this work */
                                   return __type_of_return(0);

                                return std::apply([&f](auto&& ... args) mutable -> decltype(auto) {
                                                        return f(args ...);  /* run */
                                                    }, std::move(args));
                        });
#endif

    /*
     * get a result undecided
     * a result decided will be obtained using result.get()
     */
    std::future<__type_of_return> result = mainTask->get_future();

    /* abstract tasks */
    auto voidReturnFunction = [mainTask](bool bCancel) {
                                   (*mainTask)(bCancel);
                               };

    /* create abstracted task */
    std::function<void(bool)> wrappedTask(std::move(voidReturnFunction));

    std::shared_ptr<TASK_PACKAGE> deliverTask = makeTaskPackge(std::move(wrappedTask), notify, name);

    if (false == pushTaskPackge(deliverTask, session)) {
        std::future<__type_of_return> err;
        return err;
    }

    return result;
}

template<class F, class... Args>
bool ExynosThreadPool::tossToSession(
    uint64_t session,
    std::string name,
    F &&f,
    std::function<void()> notify,
    Args&&... args) {
    ExynosLogFunctionTraceWithInfo(name.c_str());

    using __type_of_return = std::invoke_result_t<F, Args...>;

#ifdef USE_C2A_VERSION
    auto mainTask = std::make_shared<std::function<__type_of_return(bool)>>(
                            [f = std::forward<F>(f), ... args = std::forward<Args>(args)](bool bCancel) mutable -> __type_of_return {
                               if (bCancel)  /* discard this work */
                                   return __type_of_return(0);

                                return f(args ...);  /* run */
                        });
#else
    auto mainTask = std::make_shared<std::function<__type_of_return(bool)>>(
                            [f = std::forward<F>(f), args = std::make_tuple(std::forward<Args>(args) ...)](bool bCancel) mutable -> __type_of_return {
                               if (bCancel)  /* discard this work */
                                   return __type_of_return(0);

                                return std::apply([&f](auto&& ... args) mutable -> decltype(auto) {
                                                        return f(args ...);  /* run */
                                                    }, std::move(args));
                        });
#endif

    /* abstract tasks */
    auto voidReturnFunction = [mainTask](bool bCancel) {
                                   (*mainTask)(bCancel);
                               };

    /* create abstracted task */
    std::function<void(bool)> wrappedTask(std::move(voidReturnFunction));

    std::shared_ptr<TASK_PACKAGE> deliverTask = makeTaskPackge(std::move(wrappedTask), notify, name);

    return pushTaskPackge(deliverTask, session);
}

template<class T>
inline auto WaitGetResultFromFuture(std::future<T> &ret, T err, uint32_t ms = MAX_FUTURE_TIMEOUT_MS)
->decltype(auto) {
    StaticExynosLogFunctionTrace("ExynosThreadPool");

    if (ret.valid() == true) {
        if (ms == 0) {  /* blocking */
            return ret.get();
        } else {  /* set timedout */
            auto status = ret.wait_for(std::chrono::milliseconds(ms));

            if (status == std::future_status::ready) {
                return ret.get();
            }

            /* can not get a result within given time */
            // if ((status == std::future_status::deferred) ||
            //     (status == std::future_status::timeout)) {
                return err;
            // }
        }
    }

    return err;
}

#undef THREAD_POOL_LOG_ON
#undef LOG_ON
#undef LOG_ONOFF

#endif // EXYNOS_THREAD_POOL_H
