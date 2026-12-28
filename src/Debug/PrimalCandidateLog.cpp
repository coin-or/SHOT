/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "PrimalCandidateLog.h"

#include "spdlog/fmt/fmt.h"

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
} // namespace

void PrimalCandidateLog::setDirectory(const std::string& directory)
{
    std::string newFilename = directory.empty() ? "" : directory + "/primal_candidates.csv";

    if(newFilename == filename)
        return;

    if(file.is_open())
        file.close();

    filename = newFilename;
    isFileOpened = false;
    hasWritingFailed = false;
}

void PrimalCandidateLog::beginRun(int run)
{
    runNumber = run;
    summary = Summary();
}

int PrimalCandidateLog::add(const PrimalCandidate& candidate)
{
    auto sourceName = getSourceName(candidate.source);
    auto outcomeName = getOutcomeName(candidate.outcome);

    summary.numberOfCandidates++;
    summary.numberOfCandidatesByOutcome[outcomeName]++;

    auto& sourceCount = summary.numberOfCandidatesBySource[sourceName];
    sourceCount.first++;

    if(candidate.isAccepted)
    {
        summary.numberOfAcceptedCandidates++;
        sourceCount.second++;
    }

    if(candidate.isProjectedOntoBounds)
        summary.numberOfProjectedCandidates++;

    if(candidate.isRounded)
        summary.numberOfRoundedCandidates++;

    int number = summary.numberOfCandidates;

    if(filename.empty() || hasWritingFailed)
        return (number);

    if(!isFileOpened)
    {
        file.open(filename, std::ios::out | std::ios::trunc);
        isFileOpened = true;

        if(!file)
        {
            hasWritingFailed = true;
            return (number);
        }

        file << "run,candidate,iteration,source,objective,accepted,outcome,detail,projected,rounded,max_integer_error,"
                "solution_file\n";
    }

    file << runNumber << ',' << number << ',' << candidate.iteration << ',' << escapeField(sourceName) << ','
         << (std::isnan(candidate.objectiveValue) ? "" : fmt::format("{:.10g}", candidate.objectiveValue)) << ','
         << (candidate.isAccepted ? "yes" : "no") << ',' << outcomeName << ',' << escapeField(candidate.detail) << ','
         << (candidate.isProjectedOntoBounds ? "yes" : "no") << ',' << (candidate.isRounded ? "yes" : "no") << ','
         << fmt::format("{:.3e}", candidate.maximumIntegerError) << ','
         << (candidate.solutionNumber > 0 ? fmt::format("primal_solpt{}.txt", candidate.solutionNumber) : "") << '\n';

    // Flushed after each candidate, so that the file shows the last candidate after a crash or a hang
    file.flush();

    if(!file)
        hasWritingFailed = true;

    return (number);
}

std::string PrimalCandidateLog::getSourceName(E_PrimalSolutionSource source)
{
    switch(source)
    {
    case E_PrimalSolutionSource::Rootsearch:
        return ("line search");
    case E_PrimalSolutionSource::RootsearchFixedIntegers:
        return ("line search fixed");
    case E_PrimalSolutionSource::NLPFixedIntegers:
        return ("NLP fixed");
    case E_PrimalSolutionSource::NLPRelaxed:
        return ("NLP relaxed");
    case E_PrimalSolutionSource::MIPSolutionPool:
        return ("MIP solution pool");
    case E_PrimalSolutionSource::LPFixedIntegers:
        return ("LP fixed");
    case E_PrimalSolutionSource::MIPCallback:
        return ("MIP callback");
    case E_PrimalSolutionSource::InteriorPointSearch:
        return ("interior point search");
    case E_PrimalSolutionSource::ConvexBounding:
        return ("convex bounding");
    case E_PrimalSolutionSource::ExternalPrimalSolution:
        return ("external");
    case E_PrimalSolutionSource::AccurateIncumbent:
        return ("accurate incumbent");
    case E_PrimalSolutionSource::FeasibilityPump:
        return ("feasibility pump");
    case E_PrimalSolutionSource::NLPDiving:
        return ("NLP diving");
    case E_PrimalSolutionSource::FeasibilityRestart:
        return ("feasibility restart");
    case E_PrimalSolutionSource::RINS:
        return ("RINS");
    case E_PrimalSolutionSource::CenterCut:
        return ("center-cut");
    }

    return ("unknown");
}

std::string PrimalCandidateLog::getOutcomeName(E_PrimalCandidateOutcome outcome)
{
    switch(outcome)
    {
    case E_PrimalCandidateOutcome::RejectedByCallback:
        return ("rejected by callback");
    case E_PrimalCandidateOutcome::IntegersNotSnappable:
        return ("integers not snappable");
    case E_PrimalCandidateOutcome::SpecialOrderedSetsViolated:
        return ("special ordered sets violated");
    case E_PrimalCandidateOutcome::ObjectiveNotFinite:
        return ("objective not finite");
    case E_PrimalCandidateOutcome::LinearConstraintViolated:
        return ("linear constraint violated");
    case E_PrimalCandidateOutcome::QuadraticConstraintViolated:
        return ("quadratic constraint violated");
    case E_PrimalCandidateOutcome::NonlinearConstraintViolated:
        return ("nonlinear constraint violated");
    case E_PrimalCandidateOutcome::NewIncumbent:
        return ("new incumbent");
    case E_PrimalCandidateOutcome::MoreAccurateIncumbent:
        return ("more accurate incumbent");
    case E_PrimalCandidateOutcome::AddedToPool:
        return ("added to pool");
    case E_PrimalCandidateOutcome::Duplicate:
        return ("duplicate");
    case E_PrimalCandidateOutcome::PoolFull:
        return ("pool full");
    }

    return ("unknown");
}

} // namespace SHOT
