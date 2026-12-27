/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "CutLog.h"

#include "spdlog/fmt/fmt.h"

#include <algorithm>
#include <system_error>

#ifdef HAS_STD_FILESYSTEM
#include <filesystem>
namespace fs = std;
#endif

#ifdef HAS_STD_EXPERIMENTAL_FILESYSTEM
#include <experimental/filesystem>
namespace fs = std::experimental;
#endif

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

    // The shortest representation that reads back as the same value, or an empty field
    std::string formatValue(double value)
    {
        if(std::isnan(value))
            return ("");

        return (fmt::format("{}", value));
    }

    std::size_t hashPoint(const VectorDouble& point)
    {
        std::size_t hash = point.size();

        for(double value : point)
            hash ^= std::hash<double>()(value) + 0x9e3779b97f4a7c15ULL + (hash << 6) + (hash >> 2);

        return (hash);
    }
} // namespace

void CutLog::setDirectory(const std::string& directory)
{
    if(directory == directoryPath)
        return;

    if(file.is_open())
        file.close();

    directoryPath = directory;
    isFileOpened = false;
    hasWritingFailed = false;
    hasPointWritingFailed = false;
    numberOfWrittenPoints = 0;
    points.clear();
}

void CutLog::beginRun(int run)
{
    runNumber = run;
    summary = Summary();
}

int CutLog::addPoint(const VectorDouble& point, const std::function<std::string(size_t)>& getVariableName)
{
    if(!isActive() || point.empty())
        return (0);

    auto hash = hashPoint(point);
    auto range = points.equal_range(hash);

    for(auto it = range.first; it != range.second; ++it)
    {
        if(it->second.second == point)
            return (it->second.first);
    }

    if(hasPointWritingFailed)
        return (0);

    std::string pointDirectory = directoryPath + "/cutpoints";

    if(numberOfWrittenPoints == 0)
    {
        std::error_code error;
        fs::filesystem::create_directories(pointDirectory, error);

        if(error)
        {
            hasPointWritingFailed = true;
            return (0);
        }
    }

    int pointNumber = numberOfWrittenPoints + 1;
    std::ofstream pointFile(fmt::format("{}/{}.txt", pointDirectory, pointNumber), std::ios::out | std::ios::trunc);

    if(!pointFile)
    {
        hasPointWritingFailed = true;
        return (0);
    }

    for(size_t i = 0; i < point.size(); i++)
        pointFile << getVariableName(i) << ' ' << fmt::format("{}", point[i]) << '\n';

    pointFile.close();

    if(!pointFile)
    {
        hasPointWritingFailed = true;
        return (0);
    }

    numberOfWrittenPoints = pointNumber;
    points.emplace(hash, std::make_pair(pointNumber, point));
    summary.numberOfPoints++;

    return (pointNumber);
}

int CutLog::add(const Cut& cut)
{
    if(!isActive())
        return (0);

    summary.numberOfCuts++;
    summary.numberOfCutsByKind[cut.kind]++;
    summary.numberOfCutsByStatus[cut.status]++;

    if(cut.isLazy)
        summary.numberOfLazyCuts++;

    if(cut.smallestCoefficient > 0.0 && std::isfinite(cut.largestCoefficient))
    {
        double ratio = cut.largestCoefficient / cut.smallestCoefficient;

        if(ratio > summary.largestCoefficientRatio)
        {
            summary.largestCoefficientRatio = ratio;
            summary.cutWithLargestCoefficientRatio = summary.numberOfCuts;
        }
    }

    if(hasWritingFailed)
        return (summary.numberOfCuts);

    if(!isFileOpened)
    {
        file.open(directoryPath + "/cuts.csv", std::ios::out | std::ios::trunc);
        isFileOpened = true;

        if(!file)
        {
            hasWritingFailed = true;
            return (summary.numberOfCuts);
        }

        file << "run,cut,iteration,task,name,kind,source,lazy,constraint,constraint_value,point,terms,min_coefficient,"
                "max_coefficient,rhs,global,status\n";
    }

    file << runNumber << ',' << summary.numberOfCuts << ',' << cut.iteration << ',' << escapeField(cut.task) << ','
         << escapeField(cut.name) << ',' << cut.kind << ',' << escapeField(cut.source) << ','
         << (cut.isLazy ? "true" : "false") << ',' << escapeField(cut.constraint) << ','
         << formatValue(cut.constraintValue) << ',' << (cut.point > 0 ? std::to_string(cut.point) : "") << ','
         << cut.numberOfTerms << ',' << formatValue(cut.smallestCoefficient) << ','
         << formatValue(cut.largestCoefficient) << ',' << formatValue(cut.rightHandSide) << ','
         << (cut.isGlobal ? "true" : "false") << ',' << cut.status << '\n';

    // Flushed after each cut, so that the file shows the last cut after a crash or a hang
    file.flush();

    if(!file)
        hasWritingFailed = true;

    return (summary.numberOfCuts);
}

void CutLog::setTerms(Cut& cut, const std::map<int, double>& elements, double constant)
{
    cut.numberOfTerms = 0;
    cut.smallestCoefficient = NAN;
    cut.largestCoefficient = NAN;

    for(const auto& [index, coefficient] : elements)
    {
        if(coefficient == 0.0)
            continue;

        double size = std::abs(coefficient);
        cut.numberOfTerms++;

        if(cut.numberOfTerms == 1)
        {
            cut.smallestCoefficient = size;
            cut.largestCoefficient = size;
            continue;
        }

        // A NaN coefficient is kept, so that it shows in the file
        if(std::isnan(size) || size < cut.smallestCoefficient)
            cut.smallestCoefficient = size;

        if(std::isnan(size) || size > cut.largestCoefficient)
            cut.largestCoefficient = size;
    }

    cut.rightHandSide = -constant;
}

std::string CutLog::getSourceName(E_HyperplaneSource source)
{
    switch(source)
    {
    case E_HyperplaneSource::MIPOptimalRootsearch:
        return ("MIP optimal root search");
    case E_HyperplaneSource::MIPSolutionPoolRootsearch:
        return ("MIP solution pool root search");
    case E_HyperplaneSource::LPRelaxedRootsearch:
        return ("LP relaxed root search");
    case E_HyperplaneSource::MIPOptimalSolutionPoint:
        return ("MIP optimal solution point");
    case E_HyperplaneSource::MIPSolutionPoolSolutionPoint:
        return ("MIP solution pool solution point");
    case E_HyperplaneSource::LPRelaxedSolutionPoint:
        return ("LP relaxed solution point");
    case E_HyperplaneSource::LPFixedIntegers:
        return ("LP fixed integers");
    case E_HyperplaneSource::PrimalSolutionSearch:
        return ("primal solution search");
    case E_HyperplaneSource::InteriorPointSearch:
        return ("interior point search");
    case E_HyperplaneSource::MIPCallbackRelaxed:
        return ("MIP callback relaxed");
    case E_HyperplaneSource::ObjectiveRootsearch:
        return ("objective root search");
    case E_HyperplaneSource::ObjectiveCuttingPlane:
        return ("objective cutting plane");
    case E_HyperplaneSource::External:
        return ("external");
    case E_HyperplaneSource::FixedIntegerNLPSolution:
        return ("fixed integer NLP solution");
    case E_HyperplaneSource::FeasibilitySubproblem:
        return ("feasibility subproblem");
    case E_HyperplaneSource::Unknown:
        break;
    }

    return ("unknown");
}

} // namespace SHOT
