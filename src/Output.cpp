/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "Output.h"

#include "Environment.h"
#include "Utilities.h"

#include "spdlog/spdlog.h"
#include "spdlog/sinks/stdout_sinks.h"
#include "spdlog/sinks/basic_file_sink.h"
#include "spdlog/sinks/dist_sink.h"

#include <algorithm>
#include <unordered_set>

#include <iostream>

#if defined(_WIN32)
#include <windows.h>
#endif

namespace SHOT
{
bool Output::isTraceActive() const
{
#ifdef NDEBUG
    return (false);
#else
    return (logger->should_log(spdlog::level::trace));
#endif
}

bool Output::isDebugActive() const { return (logger->should_log(spdlog::level::debug)); }

void Output::flush() { logger->flush(); }

void Output::setFlushLog(bool enable)
{
    flushLog = enable;
    logger->flush_on(flushLog ? spdlog::level::trace : spdlog::level::warn);
}

void Output::setPhaseLog(const std::string& filename)
{
    phaseLogger.reset();

    if(filename.empty())
        return;

    try
    {
        auto sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(filename, true);
        phaseLogger = std::make_shared<spdlog::logger>("phases", sink);
        phaseLogger->set_pattern("%v");
        phaseLogger->flush_on(spdlog::level::info);
        phaseLogStart = std::chrono::steady_clock::now();
    }
    catch(const spdlog::spdlog_ex& e)
    {
        outputWarning(fmt::format(" Could not open phase log: {}", e.what()));
    }
}

bool Output::isPhaseLogActive() const { return (phaseLogger != nullptr); }

// Each line starts with the local time, as in the run record, and the seconds since the phase log was opened, from a
// clock that does not jump with the system clock. The phase starts at the same column on every line.
void Output::outputPhase(std::string_view phase)
{
    if(!phaseLogger)
        return;

    double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - phaseLogStart).count();
    phaseLogger->info("{} {:10.3f}  {}", Utilities::getCurrentTimeISO8601(), elapsed, phase);
}

Output::Output()
{

#if defined(_WIN32)
    SetConsoleOutputCP(CP_UTF8); // For correct output of special characters on Windows
#endif

    // The sinks are thread-safe, since, e.g., the MIP solvers of parallel bound tightening log from their threads
    consoleSink = std::make_shared<spdlog::sinks::stdout_sink_mt>();
    std::vector<spdlog::sink_ptr> sinks { consoleSink };
    logger = std::make_shared<spdlog::logger>("multi_sink", sinks.begin(), sinks.end());

    logger->set_pattern("%v");

    // The maximum level of logging to use by all sinks
    logger->set_level(spdlog::level::info);

    // Warnings and errors are written at once, e.g., to the log file, so that the reason why a call failed is there
    // when it returns, and not only when the solver is destroyed
    logger->flush_on(spdlog::level::warn);
}

Output::~Output() = default;

void Output::setPrefix(std::string prefix) { logger->set_pattern(prefix + "%v"); }

void Output::addToMessageSummary(bool isError, const std::string& message)
{
    const size_t maximumNumberOfMessages = 5;

    auto& number = isError ? messageSummary.numberOfErrors : messageSummary.numberOfWarnings;
    auto& messages = isError ? messageSummary.firstErrors : messageSummary.firstWarnings;
    number++;

    if(messages.size() < maximumNumberOfMessages)
    {
        auto start = message.find_first_not_of(' ');
        messages.push_back(start == std::string::npos ? "" : message.substr(start));
    }
}

namespace
{
    std::string getWarningDescription(E_WarningType type)
    {
        switch(type)
        {
        case E_WarningType::InvalidDualBound:
            return (
                "A dual bound passed the primal bound, so it was not valid. The final dual bound and gap may also be "
                "wrong.");
        case E_WarningType::VariablesAtMaximumBounds:
            return ("The solution is at the maximum variable bounds of SHOT, so the problem may be unbounded or need "
                    "other bounds");
        case E_WarningType::LargeCutCoefficients:
            return ("Cuts had very large coefficients. Tighter bounds on the nonlinear variables may help.");
        case E_WarningType::MIPSolverReplaced:
            return ("The selected MIP solver is not available, so another one was used");
        case E_WarningType::TreeStrategyReplaced:
            return ("The multi-tree strategy was used instead of the single-tree strategy, since the problem is "
                    "nonconvex.");
        case E_WarningType::SettingsIgnored:
            return ("Settings were ignored, since SHOT has not been compiled with the solvers they are for");
        case E_WarningType::OptionsUnrecognized:
            return ("Unrecognized options were ignored");
        }

        return ("");
    }
} // namespace

void Output::addReportedWarning(E_WarningType type, const VectorString& details)
{
    auto warning = std::find_if(reportedWarnings.begin(), reportedWarnings.end(),
        [type](const ReportedWarning& W) { return (W.type == type); });

    if(warning == reportedWarnings.end())
        warning = reportedWarnings.insert(warning, { type, getWarningDescription(type), { } });

    std::unordered_set<std::string> knownDetails(warning->details.begin(), warning->details.end());

    for(auto& detail : details)
    {
        if(knownDetails.insert(detail).second)
            warning->details.push_back(detail);
    }
}

void Output::outputCritical(std::string message)
{
    addToMessageSummary(true, message);
    logger->critical(message);
}

void Output::outputError(std::string message)
{
    addToMessageSummary(true, message);
    logger->error(message);
}

void Output::outputError(std::string message, std::string errormessage)
{
    addToMessageSummary(true, fmt::format("{}: \"{}\"", message, errormessage));
    logger->error("{}: \"{}\"", message, errormessage);
}

void Output::outputWarning(std::string message)
{
    addToMessageSummary(false, message);
    logger->warn(message);
}

void Output::outputInfo(std::string message) { logger->info(message); }

void Output::outputDebug(std::string message) { logger->debug(message); }

void Output::outputTrace([[maybe_unused]] std::string message)
{
#ifndef NDEBUG
    logger->trace(message);
#endif
}

void Output::setLogLevels(E_LogLevel consoleLogLevel, E_LogLevel fileLogLevel)
{
    // Sets the correct log levels

    assert(consoleSink != NULL);
    switch(consoleLogLevel)
    {
    case E_LogLevel::Off:
        consoleSink->set_level(spdlog::level::off);
        break;

    case E_LogLevel::Critical:
        consoleSink->set_level(spdlog::level::critical);
        break;

    case E_LogLevel::Error:
        consoleSink->set_level(spdlog::level::err);
        break;

    case E_LogLevel::Warning:
        consoleSink->set_level(spdlog::level::warn);
        break;

    case E_LogLevel::Info:
        consoleSink->set_level(spdlog::level::info);
        break;

    case E_LogLevel::Debug:
        consoleSink->set_level(spdlog::level::debug);
        break;

    case E_LogLevel::Trace:
        consoleSink->set_level(spdlog::level::trace);
        break;

    default:
        break;
    }

    if(fileSink != NULL)
        switch(fileLogLevel)
        {
        case E_LogLevel::Off:
            fileSink->set_level(spdlog::level::off);
            break;

        case E_LogLevel::Critical:
            fileSink->set_level(spdlog::level::critical);
            break;

        case E_LogLevel::Error:
            fileSink->set_level(spdlog::level::err);
            break;

        case E_LogLevel::Warning:
            fileSink->set_level(spdlog::level::warn);
            break;

        case E_LogLevel::Info:
            fileSink->set_level(spdlog::level::info);
            break;

        case E_LogLevel::Debug:
            fileSink->set_level(spdlog::level::debug);
            break;

        case E_LogLevel::Trace:
            fileSink->set_level(spdlog::level::trace);
            break;

        default:
            break;
        }

    // Also set the level for the main logger
    if((int)consoleLogLevel <= (int)fileLogLevel)
    {
        logger->set_level((spdlog::level::level_enum)consoleLogLevel);
    }
    else
    {
        logger->set_level((spdlog::level::level_enum)fileLogLevel);
    }
}

void Output::setConsoleSink(std::shared_ptr<spdlog::sinks::sink> newSink)
{
    // The sink of the caller need not be thread-safe, but the MIP solvers of parallel bound tightening log from their
    // threads, so it gets the messages one at a time through a sink with a lock, which has the level instead
    auto lockedSink = std::make_shared<spdlog::sinks::dist_sink_mt>();
    lockedSink->add_sink(newSink);
    newSink->set_level(spdlog::level::trace);

    // copy loglevel from previous consoleSink
    lockedSink->set_level(consoleSink->level());
    // set our pattern
    lockedSink->set_pattern("%v");

    // install new consoleSink
    consoleSink = lockedSink;
    logger->sinks()[0] = consoleSink;
}

void Output::setFileSink(std::string filename)
{
    logFile = filename;
    fileSink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(filename, true);
    fileSink->set_pattern("%v");
    fileSink->set_level(consoleSink->level());

    std::vector<spdlog::sink_ptr> sinks { consoleSink, fileSink };
    logger = std::make_shared<spdlog::logger>("multi_sink", sinks.begin(), sinks.end());

    logger->set_pattern("%v");
    setFlushLog(flushLog);
}

int OutputStream::overflow(int c)
{
    if(std::istream::traits_type::to_char_type(c) != '\n')
    {
        ss.put(std::istream::traits_type::to_char_type(c));
    }
    else
    {
        switch(logLevel)
        {
        case(E_LogLevel::Info):
            env->output->outputInfo(fmt::format("      | {} ", ss.str()));
            break;

        case(E_LogLevel::Debug):
            env->output->outputDebug(fmt::format("      | {} ", ss.str()));
            break;

        case(E_LogLevel::Error):
            env->output->outputError(fmt::format("      | {} ", ss.str()));
            break;

        case(E_LogLevel::Warning):
            env->output->outputWarning(fmt::format("      | {} ", ss.str()));
            break;

        case(E_LogLevel::Trace):
            env->output->outputTrace(fmt::format("      | {} ", ss.str()));
            break;

        default:
            break;
        }
        ss.str(std::string());
    }

    return 0;
}
} // namespace SHOT