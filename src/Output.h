/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "Enums.h"
#include "Structs.h"
#include <chrono>
#include <memory>
#include <string_view>

// The fmt library of spdlog, which SHOT uses to format messages
#include "spdlog/fmt/fmt.h"

// Declared instead of included, so that the files that include this header do not need to parse spdlog
namespace spdlog
{
class logger;

namespace sinks
{
    class sink;
} // namespace sinks
} // namespace spdlog

namespace SHOT
{

// The warnings and errors since the summary was reset, with the first few of each, for the run record
struct MessageSummary
{
    int numberOfWarnings = 0;
    int numberOfErrors = 0;
    VectorString firstWarnings;
    VectorString firstErrors;
};

class DllExport Output
{
public:
    Output();
    virtual ~Output();

    void outputCritical(std::string message);
    void outputError(std::string message);
    void outputError(std::string message, std::string errormessage);
    void outputWarning(std::string message);
    void outputInfo(std::string message);
    void outputDebug(std::string message);
    void outputTrace(std::string message);

    // Whether trace output is written at all, so that the messages are not built when they are not used. Trace
    // output is compiled out in release builds.
    bool isTraceActive() const;
    bool isDebugActive() const;

    void setLogLevels(E_LogLevel consoleLogLevel, E_LogLevel fileLogLevel);

    void setConsoleSink(std::shared_ptr<spdlog::sinks::sink> newSink);

    void setFileSink(std::string filename);
    const std::string& getLogFile() const { return logFile; }

    void flush();
    void setFlushLog(bool enable);
    void setPhaseLog(const std::string& filename);
    bool isPhaseLogActive() const;
    void outputPhase(std::string_view phase);

    void setPrefix(std::string prefix);

    // Adds a warning to those shown in the solution report, merged with an earlier one of the same type. It is not
    // written to the log here.
    void addReportedWarning(E_WarningType type, const VectorString& details = { });
    void resetReportedWarnings() { reportedWarnings.clear(); }
    const std::vector<ReportedWarning>& getReportedWarnings() const { return reportedWarnings; }

    void resetMessageSummary() { messageSummary = MessageSummary(); }
    const MessageSummary& getMessageSummary() const { return messageSummary; }

private:
    std::shared_ptr<spdlog::sinks::sink> consoleSink;
    std::shared_ptr<spdlog::sinks::sink> fileSink;

    std::shared_ptr<spdlog::logger> logger;
    std::shared_ptr<spdlog::logger> phaseLogger;
    std::chrono::steady_clock::time_point phaseLogStart;
    bool flushLog = false;
    std::string logFile;

    MessageSummary messageSummary;
    std::vector<ReportedWarning> reportedWarnings;
    void addToMessageSummary(bool isError, const std::string& message);
};

class Environment;
using EnvironmentPtr = std::shared_ptr<Environment>;

class OutputStream : public std::streambuf, public std::ostream
{
private:
    EnvironmentPtr env;
    std::stringstream ss;
    E_LogLevel logLevel;

public:
    OutputStream(EnvironmentPtr envPtr, E_LogLevel logLevel) : std::ostream(this), env(envPtr), logLevel(logLevel) { }

    int overflow(int c = std::istream::traits_type::eof());
};
}