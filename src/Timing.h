/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "Environment.h"
#include "Timer.h"

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

namespace SHOT
{

class Timing
{
public:
    inline Timing() = default;

    inline ~Timing() { timers.clear(); }

    inline void createTimer(std::string name, std::string description) { timers.emplace_back(name, description); }

    // Returns false if the timer was already running or does not exist
    inline bool startTimer(std::string name)
    {
        auto timer = std::find_if(timers.begin(), timers.end(), [name](Timer const& T) { return (T.name == name); });

        if(timer == timers.end())
        {
            // env->output->outputError("Timer with name  \"" + name + "\" not found!");
            return (false);
        }

        return (timer->start());
    }

    inline void stopTimer(std::string name)
    {
        auto timer = std::find_if(timers.begin(), timers.end(), [name](Timer const& T) { return (T.name == name); });

        if(timer == timers.end())
        {
            // env->output->outputError("Timer with name  \"" + name + "\" not found!");
            return;
        }

        timer->stop();
    }

    inline void restartTimer(std::string name)
    {
        auto timer = std::find_if(timers.begin(), timers.end(), [name](Timer const& T) { return (T.name == name); });

        if(timer == timers.end())
        {
            // env->output->outputError("Timer with name  \"" + name + "\" not found!");
            return;
        }

        timer->restart();
    }

    inline double getElapsedTime(std::string name)
    {
        auto timer = std::find_if(timers.begin(), timers.end(), [name](Timer const& T) { return (T.name == name); });

        if(timer == timers.end())
        {
            // env->output->outputError("Timer with name  \"" + name + "\" not found!");
            return (0.0);
        }

        return (timer->elapsed());
    }

    std::vector<Timer> timers;
};

// Measures the time of a scope: the timer is started unless it is already running, and stopped at the end of the scope,
// or by stop(), only if it was started here. A nested scope with the same timer then does not stop the timer of the
// enclosing one, and the timer is also stopped when the scope is left by an early return or an exception.
class ScopedTimer
{
public:
    ScopedTimer(TimingPtr timingPtr, std::string timerName) : timing(std::move(timingPtr)), name(std::move(timerName))
    {
        isStarted = timing->startTimer(name);
    }

    ~ScopedTimer() { stop(); }

    ScopedTimer(const ScopedTimer&) = delete;
    ScopedTimer& operator=(const ScopedTimer&) = delete;

    inline void stop()
    {
        if(isStarted)
            timing->stopTimer(name);

        isStarted = false;
    }

private:
    TimingPtr timing;
    std::string name;
    bool isStarted = false;
};

} // namespace SHOT