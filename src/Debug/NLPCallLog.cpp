/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "NLPCallLog.h"

#include "spdlog/fmt/fmt.h"

#include <cstdint>

namespace SHOT
{

namespace
{
    // A field that has a comma, a quote or a line break is quoted, with its quotes doubled
    std::string escapeField(const std::string& field)
    {
        if(field.find_first_of(",\"\n\r") == std::string::npos)
            return (field);

        std::string escaped = "\"";

        for(char c : field)
        {
            if(c == '"')
                escaped += '"';

            escaped += c;
        }

        return (escaped + "\"");
    }

    // An unknown value, e.g., the objective value of an infeasible problem, is an empty field
    std::string formatObjectiveValue(double value) { return (std::isnan(value) ? "" : fmt::format("{:.10g}", value)); }

    std::string formatViolation(double value) { return (std::isnan(value) ? "" : fmt::format("{:.3e}", value)); }
} // namespace

void NLPCallLog::setDirectory(const std::string& directory)
{
    std::string newFilename = directory.empty() ? "" : directory + "/primalnlp_summary.csv";

    if(newFilename == filename)
        return;

    if(file.is_open())
        file.close();

    filename = newFilename;
    isFileOpened = false;
    hasWritingFailed = false;
}

void NLPCallLog::beginRun(int run)
{
    runNumber = run;
    summary = Summary();
}

void NLPCallLog::add(const NLPCall& call)
{
    summary.numberOfCalls++;
    summary.numberOfCallsByStatus[getStatusName(call.status)]++;
    summary.totalTime += call.time;

    if(call.iterations > 0)
        summary.totalIterations += call.iterations;

    if(call.retryOf > 0)
        summary.numberOfRetries++;

    if(call.isAccepted.value_or(false))
        summary.numberOfAcceptedSolutions++;

    if(summary.slowestCall == 0 || call.time > summary.slowestCallTime)
    {
        summary.slowestCall = call.call;
        summary.slowestCallIteration = call.iteration;
        summary.slowestCallTime = call.time;
        summary.slowestCallStatus = getStatusName(call.status);
    }

    if(filename.empty() || hasWritingFailed)
        return;

    if(!isFileOpened)
    {
        file.open(filename, std::ios::out | std::ios::trunc);
        isFileOpened = true;

        if(!file)
        {
            hasWritingFailed = true;
            return;
        }

        file << "run,call,iteration,candidate,candidates,source,problem,solver,start,fixed_variables,fixed_values_hash,"
                "status,objective,max_violation,max_violation_constraint,iterations,time,retry_of,accepted,primal_"
                "candidate\n";
    }

    file << runNumber << ',' << call.call << ',' << call.iteration << ',' << call.candidate << ','
         << call.numberOfCandidates << ',' << escapeField(call.source) << ',' << escapeField(call.problem) << ','
         << escapeField(call.solver) << ',' << escapeField(call.start) << ',' << call.numberOfFixedVariables << ','
         << call.fixedValuesHash << ',' << getStatusName(call.status) << ','
         << formatObjectiveValue(call.objectiveValue) << ',' << formatViolation(call.maximumViolation) << ','
         << escapeField(call.maximumViolationConstraint) << ','
         << (call.iterations >= 0 ? std::to_string(call.iterations) : "") << ',' << fmt::format("{:.3f}", call.time)
         << ',' << (call.retryOf > 0 ? std::to_string(call.retryOf) : "") << ','
         << (call.isAccepted ? (*call.isAccepted ? "yes" : "no") : "") << ','
         << (call.primalCandidate > 0 ? std::to_string(call.primalCandidate) : "") << '\n';

    // Flushed after each call, so that the file shows the last call after a crash or a hang
    file.flush();

    if(!file)
        hasWritingFailed = true;
}

std::string NLPCallLog::getStatusName(E_NLPSolutionStatus status)
{
    switch(status)
    {
    case E_NLPSolutionStatus::Feasible:
        return ("feasible");
    case E_NLPSolutionStatus::Optimal:
        return ("optimal");
    case E_NLPSolutionStatus::Infeasible:
        return ("infeasible");
    case E_NLPSolutionStatus::Unbounded:
        return ("unbounded");
    case E_NLPSolutionStatus::IterationLimit:
        return ("iteration limit");
    case E_NLPSolutionStatus::TimeLimit:
        return ("time limit");
    case E_NLPSolutionStatus::Error:
        return ("error");
    }

    return ("unknown");
}

std::string NLPCallLog::hashFixedValues(const VectorInteger& indexes, const VectorDouble& values)
{
    std::uint64_t hash = 14695981039346656037ULL;

    auto addValue = [&](std::int64_t value)
    {
        for(int i = 0; i < 8; i++)
        {
            hash ^= static_cast<std::uint64_t>(value >> (8 * i)) & 0xff;
            hash *= 1099511628211ULL;
        }
    };

    for(size_t i = 0; i < indexes.size() && i < values.size(); i++)
    {
        addValue(indexes[i]);
        addValue(static_cast<std::int64_t>(std::llround(values[i])));
    }

    return (fmt::format("{:016x}", hash));
}

} // namespace SHOT
