/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "Results.h"

#include <algorithm>
#include <iomanip>
#include <limits>

#include "Callback.h"
#include "Iteration.h"
#include "Output.h"
#include "Results.h"
#include "Settings.h"
#include "Timing.h"
#include "Utilities.h"

#include "Model/ObjectiveFunction.h"
#include "Model/Problem.h"
#include "Model/Variables.h"

#include "DualSolver.h"
#include "Debug/RunRecord.h"
#include "MIPSolver/IMIPSolver.h"

namespace SHOT
{

void Results::addDualSolution(DualSolution solution)
{
    if(dualSolutions.size() == 0)
    {
        dualSolutions.push_back(solution);
    }
    else
    {
        dualSolutions.at(0) = solution;
    }
}

E_PrimalCandidateOutcome Results::addPrimalSolution(PrimalSolution solution)
{
    bool isDifferent = true;

    for(auto& S : this->primalSolutions)
    {
        if(Utilities::isDifferent(S.point, solution.point))
            continue;

        isDifferent = false;
        break;
    }

    if(!isDifferent) // The same solution point is already saved
    {
        env->output->outputDebug(fmt::format(
            "         Primal solution candidate with objective value {} already known.", solution.objValue));
        return (E_PrimalCandidateOutcome::Duplicate);
    }

    bool isMinimize = env->problem->objectiveFunction->properties.isMinimize;

    auto isBetter
        = [isMinimize](double first, double second) { return (isMinimize ? first < second : first > second); };

    if((!accuratePrimalSolution || isBetter(solution.objValue, accuratePrimalSolution->objValue))
        && isAccurate(solution))
        accuratePrimalSolution = solution;

    auto maxError = [](const PrimalSolution& S)
    {
        return (std::max({ S.maxDeviatingConstraintLinear.value, S.maxDeviatingConstraintQuadratic.value,
            S.maxDeviatingConstraintNonlinear.value }));
    };

    // Whether the solution has the same objective value as another one but a smaller constraint error
    auto isMoreAccurateThan = [&solution, &maxError](const PrimalSolution& S)
    { return (Utilities::isAlmostEqual(solution.objValue, S.objValue, 1e-10) && maxError(solution) < maxError(S)); };

    // The solutions are sorted with the best one first, so the first one is the incumbent and the last one is the
    // worst one in the solution pool
    bool isIncumbent
        = this->primalSolutions.empty() || isBetter(solution.objValue, this->primalSolutions.front().objValue);

    // A solution similar to the incumbent but with a smaller constraint error replaces it. This is not a genuine
    // objective improvement, so it must not reset the primal-stagnation / reduction-cut-without-effect counters, or
    // repeatedly finding near-duplicate points with shrinking numerical error would perpetually reset those counters
    // and prevent the stagnation-based termination criteria from ever triggering.
    bool replacesIncumbent = !isIncumbent && isMoreAccurateThan(this->primalSolutions.front());

    // A solution that is only added to the solution pool is not an improvement of the primal bound
    bool isPrimalImprovement = isIncumbent || replacesIncumbent;

    int poolSize = env->settings->getSetting<int>("Output.SaveNumberOfSolutions");

    if((int)this->primalSolutions.size() >= poolSize)
    {
        // A new incumbent is always saved. Since the objective values are only compared up to a tolerance, it can
        // replace an incumbent whose objective value is the same but which is better than the worst one in the pool
        if(!isPrimalImprovement && !isBetter(solution.objValue, this->primalSolutions.back().objValue)
            && !isMoreAccurateThan(this->primalSolutions.back()))
        {
            env->output->outputDebug(fmt::format(
                "        Primal solution {} from {} is not better than the solutions in the full solution pool, so it "
                "will not be saved.",
                solution.objValue, solution.sourceDescription));
            return (E_PrimalCandidateOutcome::PoolFull);
        }

        // The solution replaces the worst one in the solution pool
        this->primalSolutions.pop_back();
    }

    // The solution is put after those that are at least as good, except that a new incumbent is put first
    auto position = isPrimalImprovement
        ? this->primalSolutions.begin()
        : std::upper_bound(this->primalSolutions.begin(), this->primalSolutions.end(), solution,
              [&isBetter](const PrimalSolution& first, const PrimalSolution& second)
              { return (isBetter(first.objValue, second.objValue)); });

    this->primalSolutions.insert(position, solution);

    if(isPrimalImprovement)
    {
        this->primalSolution = solution.point;
        this->setPrimalBound(solution.objValue, isIncumbent, solution.sourceType);

        if(this->primalSolutions.size() == 1)
            env->output->outputDebug(fmt::format(
                "        First primal solution {} from {} found.", solution.objValue, solution.sourceDescription));
        else
            env->output->outputDebug(fmt::format("        New (currently best) primal solution {} from {} found.",
                solution.objValue, solution.sourceDescription));
    }
    else
    {
        env->output->outputDebug(fmt::format("        New primal solution {} from {} found and added to solution pool.",
            solution.objValue, solution.sourceDescription));
    }

    env->solutionStatistics.numberOfFoundPrimalSolutions++;

    if(isPrimalImprovement && env->solutionStatistics.hasInfeasibilityRepairBeenPerformedSincePrimalImprovement)
    {
        env->solutionStatistics.numberOfPrimalImprovementsAfterInfeasibilityRepair++;
        env->solutionStatistics.hasInfeasibilityRepairBeenPerformedSincePrimalImprovement = false;
    }

    if(isPrimalImprovement && env->solutionStatistics.hasReductionCutBeenAddedSincePrimalImprovement)
    {
        env->solutionStatistics.numberOfPrimalImprovementsAfterReductionCut++;
        env->solutionStatistics.hasReductionCutBeenAddedSincePrimalImprovement = false;
    }

    // Saves statistics for the sources of primal solutions
    auto element = this->primalSolutionSourceStatistics.emplace(solution.sourceType, 1);

    if(!element.second)
    {
        // Element already exists
        element.first->second += 1;
    }

    // Write the new primal point to a file
    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        auto filename
            = fmt::format("{}/primal_solpt{}.txt", env->settings->getSetting<std::string>("Output.Debug.Path"),
                env->solutionStatistics.numberOfFoundPrimalSolutions);

        savePrimalSolutionToFile(solution, env->problem->allVariables, filename);
    }

    if(env->callbacks->isActive(E_CallbackLocation::NewPrimalSolution))
    {
        auto context = std::make_shared<NewPrimalSolutionContext>(
            env, solution.point, solution.objValue, solution.sourceType, isIncumbent);
        env->callbacks->invoke(*context);
        context->invalidate();
    }

    if(isIncumbent)
        return (E_PrimalCandidateOutcome::NewIncumbent);

    return (
        replacesIncumbent ? E_PrimalCandidateOutcome::MoreAccurateIncumbent : E_PrimalCandidateOutcome::AddedToPool);
}

bool Results::isPrimalSolutionAtArtificialBound()
{
    return (hasPrimalSolution() && env->problem->getVariablesAtArtificialBounds(primalSolution).size() > 0);
}

bool Results::isRelativeObjectiveGapToleranceMet()
{
    // The dual bound may only be valid with the artificial bounds, beyond which there may be better solutions
    if(isPrimalSolutionAtArtificialBound())
        return (false);

    if(this->getRelativeGlobalObjectiveGap() <= env->settings->getSetting<double>("Termination.ObjectiveGap.Relative"))
    {
        return (true);
    }
    else
    {
        return (false);
    }
}

bool Results::isAbsoluteObjectiveGapToleranceMet()
{
    if(isPrimalSolutionAtArtificialBound())
        return (false);

    if(this->getAbsoluteGlobalObjectiveGap() <= env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute"))
    {
        return (true);
    }
    else
    {
        return (false);
    }
}

Results::Results(EnvironmentPtr envPtr) : env(envPtr) { }

double Results::getMaximumConstraintError(const VectorDouble& point)
{
    if(env->problem->numericConstraints.empty())
        return (0.0);

    return (env->problem->getMaxNumericConstraintValue(point, env->problem->numericConstraints).error);
}

bool Results::isAccurate(const PrimalSolution& solution)
{
    double constraintTolerance = env->settings->getSetting<double>("Termination.ConstraintTolerance");

    return ((solution.integerRoundingPerformed || solution.maxIntegerToleranceError <= constraintTolerance)
        && getMaximumConstraintError(solution.point) <= constraintTolerance);
}

void Results::useAccuratePrimalSolution()
{
    if(!hasPrimalSolution() || !accuratePrimalSolution || primalSolutions.empty())
        return;

    // A point accepted with the primal tolerances, e.g. from a relaxation, can have a better objective value than any
    // feasible solution when the objective is sensitive to the constraint violation, or to a discrete variable that is
    // only integral to Primal.Tolerance.Integer, e.g., a binary variable of 1e-6 that relaxes a big-M constraint. A
    // solution that fulfils the constraints and is integral to Termination.ConstraintTolerance is then reported instead
    // of an incumbent that is not, if its objective value is within the termination gap tolerances of the incumbent and
    // an objective gap that has been closed stays closed.
    auto absoluteGapTolerance = env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute");
    auto relativeGapTolerance = env->settings->getSetting<double>("Termination.ObjectiveGap.Relative");

    auto& incumbent = primalSolutions.front();
    auto& solution = *accuratePrimalSolution;

    auto isWithinGapTolerances = [&](double first, double second)
    {
        double difference = std::abs(first - second);
        return (
            difference <= absoluteGapTolerance || difference / ((1e-10) + std::abs(second)) <= relativeGapTolerance);
    };

    int poolSize = env->settings->getSetting<int>("Output.SaveNumberOfSolutions");

    bool isInSolutionPool = std::any_of(primalSolutions.begin(), primalSolutions.end(),
        [&solution](const PrimalSolution& S) { return (!Utilities::isDifferent(S.point, solution.point)); });

    if(solution.objValue == incumbent.objValue || !isWithinGapTolerances(solution.objValue, incumbent.objValue)
        || (isWithinGapTolerances(getGlobalDualBound(), incumbent.objValue)
            && !isWithinGapTolerances(getGlobalDualBound(), solution.objValue))
        || isAccurate(incumbent))
    {
        // Otherwise, the solution is put back in the solution pool, from which better solutions that do not fulfil
        // the constraints to the tolerance may have removed it, but it does not replace the incumbent
        if(isInSolutionPool || poolSize < 2)
            return;

        if((int)primalSolutions.size() >= poolSize)
            primalSolutions.pop_back();

        bool isMinimize = env->problem->objectiveFunction->properties.isMinimize;

        primalSolutions.insert(
            std::upper_bound(primalSolutions.begin() + 1, primalSolutions.end(), solution,
                [isMinimize](const PrimalSolution& first, const PrimalSolution& second)
                { return (isMinimize ? first.objValue < second.objValue : first.objValue > second.objValue); }),
            solution);

        return;
    }

    env->output->outputDebug(fmt::format("        The primal solution {} from {} replaces the incumbent {}, which "
                                         "violates the constraints by {}.",
        solution.objValue, solution.sourceDescription, incumbent.objValue, getMaximumConstraintError(incumbent.point)));

    // The solution may also be in the solution pool already
    primalSolutions.erase(
        std::remove_if(primalSolutions.begin(), primalSolutions.end(),
            [&solution](const PrimalSolution& S) { return (!Utilities::isDifferent(S.point, solution.point)); }),
        primalSolutions.end());

    if((int)primalSolutions.size() >= poolSize)
        primalSolutions.pop_back();

    primalSolutions.insert(primalSolutions.begin(), solution);
    primalSolution = solution.point;

    // The bound history shows the change as the swap, since the solution was found earlier and the primal bound may get
    // worse
    setPrimalBound(solution.objValue, false, E_PrimalSolutionSource::AccurateIncumbent);
}

Results::~Results()
{
    iterations.clear();
    primalSolution.clear();
    primalSolutions.clear();
    dualSolutions.clear();
}

std::string Results::getResultsOSrL()
{
    using namespace tinyxml2;

    XMLDocument osrlDocument;

    auto osrlNode = osrlDocument.NewElement("osrl");
    osrlNode->SetAttribute("xmlns", "os.optimizationservices.org");
    osrlNode->SetAttribute("xmlns:xsi", "http://www.w3.org/2001/XMLSchema-instance");
    osrlNode->SetAttribute(
        "xmlns:schemaLocation", "os.optimizationservices.org http://www.optimizationservices.org/schemas/2.0/OSrL.xsd");

    osrlDocument.InsertFirstChild(osrlNode);

    auto generalNode = osrlDocument.NewElement("general");

    auto instanceNameNode = osrlDocument.NewElement("instanceName");
    instanceNameNode->SetText(env->settings->getSetting<std::string>("Input.ProblemName").c_str());
    generalNode->InsertFirstChild(instanceNameNode);

    std::stringstream ssSolver;
    ssSolver << "Supporting Hyperplane Optimization Toolkit, version ";
    ssSolver << SHOT_VERSION_MAJOR << "." << SHOT_VERSION_MINOR << "." << SHOT_VERSION_PATCH << SHOT_VERSION_SUFFIX;
    auto solver = ssSolver.str();

    auto solverInvoked = osrlDocument.NewElement("solverInvoked");
    solverInvoked->SetText(solver.c_str());
    generalNode->InsertFirstChild(solverInvoked);

    auto otherResultsNode = osrlDocument.NewElement("otherResults");
    otherResultsNode->SetAttribute("numberOfOtherResults", "1");
    auto otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "UsedOptions");
    otherNode->SetText(env->settings->getSettingsAsString(false, true).c_str());
    otherResultsNode->InsertFirstChild(otherNode);

    // Problem classification and type information
    bool isReformulated = (env->problem != env->reformulatedProblem);

    // Original problem classification
    std::string problemClassificationOrig;
    if(env->problem->properties.isLPProblem)
        problemClassificationOrig = "LP";
    else if(env->problem->properties.isMILPProblem)
        problemClassificationOrig = "MILP";
    else if(env->problem->properties.isQPProblem)
        problemClassificationOrig = "QP";
    else if(env->problem->properties.isQCQPProblem)
        problemClassificationOrig = "QCQP";
    else if(env->problem->properties.isMIQPProblem)
        problemClassificationOrig = "MIQP";
    else if(env->problem->properties.isMIQCQPProblem)
        problemClassificationOrig = "MIQCQP";
    else if(env->problem->properties.isNLPProblem)
        problemClassificationOrig = "NLP";
    else if(env->problem->properties.isMINLPProblem)
        problemClassificationOrig = "MINLP";

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalProblemClassification");
    otherNode->SetAttribute("value", problemClassificationOrig.c_str());
    otherNode->SetAttribute("description", "Classification of the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    if(env->problem->properties.convexity == E_ProblemConvexity::Convex)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "OriginalProblemConvexity");
        otherNode->SetAttribute("value", "convex");
        otherNode->SetAttribute("description", "Convexity of the original problem");
        otherResultsNode->InsertEndChild(otherNode);
    }
    else if(env->problem->properties.convexity == E_ProblemConvexity::Nonconvex)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "OriginalProblemConvexity");
        otherNode->SetAttribute("value", "nonconvex");
        otherNode->SetAttribute("description", "Convexity of the original problem");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto convexityDescription = getUserSpecifiedConvexityDescription(); convexityDescription != "")
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "UserSpecifiedConvexity");
        otherNode->SetAttribute("value", convexityDescription.c_str());
        otherNode->SetAttribute("description", "Convexity specified by the user instead of detected");
        otherResultsNode->InsertEndChild(otherNode);
    }

    // Reformulated problem classification
    if(isReformulated)
    {
        std::string problemClassificationRef;
        if(env->reformulatedProblem->properties.isLPProblem)
            problemClassificationRef = "LP";
        else if(env->reformulatedProblem->properties.isMILPProblem)
            problemClassificationRef = "MILP";
        else if(env->reformulatedProblem->properties.isQPProblem)
            problemClassificationRef = "QP";
        else if(env->reformulatedProblem->properties.isQCQPProblem)
            problemClassificationRef = "QCQP";
        else if(env->reformulatedProblem->properties.isMIQPProblem)
            problemClassificationRef = "MIQP";
        else if(env->reformulatedProblem->properties.isMIQCQPProblem)
            problemClassificationRef = "MIQCQP";
        else if(env->reformulatedProblem->properties.isNLPProblem)
            problemClassificationRef = "NLP";
        else if(env->reformulatedProblem->properties.isMINLPProblem)
            problemClassificationRef = "MINLP";

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedProblemClassification");
        otherNode->SetAttribute("value", problemClassificationRef.c_str());
        otherNode->SetAttribute("description", "Classification of the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);

        if(env->reformulatedProblem->properties.convexity == E_ProblemConvexity::Convex)
        {
            otherNode = osrlDocument.NewElement("other");
            otherNode->SetAttribute("name", "ReformulatedProblemConvexity");
            otherNode->SetAttribute("value", "convex");
            otherNode->SetAttribute("description", "Convexity of the reformulated problem");
            otherResultsNode->InsertEndChild(otherNode);
        }
        else if(env->reformulatedProblem->properties.convexity == E_ProblemConvexity::Nonconvex)
        {
            otherNode = osrlDocument.NewElement("other");
            otherNode->SetAttribute("name", "ReformulatedProblemConvexity");
            otherNode->SetAttribute("value", "nonconvex");
            otherNode->SetAttribute("description", "Convexity of the reformulated problem");
            otherResultsNode->InsertEndChild(otherNode);
        }
    }

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalProblemObjectiveDirection");
    otherNode->SetAttribute("value", env->problem->objectiveFunction->properties.isMinimize ? "minimize" : "maximize");
    otherNode->SetAttribute("description", "Whether the original problem is a minimization or maximization problem");
    otherResultsNode->InsertEndChild(otherNode);

    // Original problem sizes
    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalNumberOfVariables");
    otherNode->SetAttribute("value", env->problem->properties.numberOfVariables);
    otherNode->SetAttribute("description", "Number of variables in the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalNumberOfRealVariables");
    otherNode->SetAttribute("value", env->problem->properties.numberOfRealVariables);
    otherNode->SetAttribute("description", "Number of real variables in the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalNumberOfBinaryVariables");
    otherNode->SetAttribute("value", env->problem->properties.numberOfBinaryVariables);
    otherNode->SetAttribute("description", "Number of binary variables in the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalNumberOfIntegerVariables");
    otherNode->SetAttribute("value", env->problem->properties.numberOfIntegerVariables);
    otherNode->SetAttribute("description", "Number of integer variables in the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalNumberOfConstraints");
    otherNode->SetAttribute("value", env->problem->properties.numberOfNumericConstraints);
    otherNode->SetAttribute("description", "Number of constraints in the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalNumberOfLinearConstraints");
    otherNode->SetAttribute("value",
        env->problem->properties.numberOfLinearConstraints - env->problem->properties.numberOfAddedLinearizations);
    otherNode->SetAttribute("description", "Number of linear constraints in the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalNumberOfConvexQuadraticConstraints");
    otherNode->SetAttribute("value", env->problem->properties.numberOfConvexQuadraticConstraints);
    otherNode->SetAttribute("description", "Number of convex quadratic constraints in the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalNumberOfNonconvexQuadraticConstraints");
    otherNode->SetAttribute("value", env->problem->properties.numberOfNonconvexQuadraticConstraints);
    otherNode->SetAttribute("description", "Number of nonconvex quadratic constraints in the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalNumberOfConvexNonlinearConstraints");
    otherNode->SetAttribute("value", env->problem->properties.numberOfConvexNonlinearConstraints);
    otherNode->SetAttribute("description", "Number of convex nonlinear constraints in the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "OriginalNumberOfNonconvexNonlinearConstraints");
    otherNode->SetAttribute("value", env->problem->properties.numberOfNonconvexNonlinearConstraints);
    otherNode->SetAttribute("description", "Number of nonconvex nonlinear constraints in the original problem");
    otherResultsNode->InsertEndChild(otherNode);

    // Reformulated problem sizes
    if(isReformulated)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedProblemObjectiveDirection");
        otherNode->SetAttribute(
            "value", env->reformulatedProblem->objectiveFunction->properties.isMinimize ? "minimize" : "maximize");
        otherNode->SetAttribute(
            "description", "Whether the reformulated problem is a minimization or maximization problem");
        otherResultsNode->InsertEndChild(otherNode);

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedNumberOfVariables");
        otherNode->SetAttribute("value", env->reformulatedProblem->properties.numberOfVariables);
        otherNode->SetAttribute("description", "Number of variables in the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedNumberOfRealVariables");
        otherNode->SetAttribute("value", env->reformulatedProblem->properties.numberOfRealVariables);
        otherNode->SetAttribute("description", "Number of real variables in the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedNumberOfBinaryVariables");
        otherNode->SetAttribute("value", env->reformulatedProblem->properties.numberOfBinaryVariables);
        otherNode->SetAttribute("description", "Number of binary variables in the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedNumberOfIntegerVariables");
        otherNode->SetAttribute("value", env->reformulatedProblem->properties.numberOfIntegerVariables);
        otherNode->SetAttribute("description", "Number of integer variables in the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedNumberOfConstraints");
        otherNode->SetAttribute("value", env->reformulatedProblem->properties.numberOfNumericConstraints);
        otherNode->SetAttribute("description", "Number of constraints in the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedNumberOfLinearConstraints");
        otherNode->SetAttribute("value",
            env->reformulatedProblem->properties.numberOfLinearConstraints
                - env->reformulatedProblem->properties.numberOfAddedLinearizations);
        otherNode->SetAttribute("description", "Number of linear constraints in the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedNumberOfConvexQuadraticConstraints");
        otherNode->SetAttribute("value", env->reformulatedProblem->properties.numberOfConvexQuadraticConstraints);
        otherNode->SetAttribute("description", "Number of convex quadratic constraints in the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedNumberOfNonconvexQuadraticConstraints");
        otherNode->SetAttribute("value", env->reformulatedProblem->properties.numberOfNonconvexQuadraticConstraints);
        otherNode->SetAttribute("description", "Number of nonconvex quadratic constraints in the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedNumberOfConvexNonlinearConstraints");
        otherNode->SetAttribute("value", env->reformulatedProblem->properties.numberOfConvexNonlinearConstraints);
        otherNode->SetAttribute("description", "Number of convex nonlinear constraints in the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "ReformulatedNumberOfNonconvexNonlinearConstraints");
        otherNode->SetAttribute("value", env->reformulatedProblem->properties.numberOfNonconvexNonlinearConstraints);
        otherNode->SetAttribute("description", "Number of nonconvex nonlinear constraints in the reformulated problem");
        otherResultsNode->InsertEndChild(otherNode);
    }

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "DualObjectiveBound");
    otherNode->SetAttribute("value", globalDualBound);
    otherNode->SetAttribute("description", "The dual bound for the objective");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "PrimalObjectiveBound");
    otherNode->SetAttribute("value", currentPrimalBound);
    otherNode->SetAttribute("description", "The primal bound for the objective");
    otherResultsNode->InsertEndChild(otherNode);

    // There are no iterations if SHOT terminated before solving the problem, e.g., since bound tightening showed that
    // it is infeasible
    if(getNumberOfIterations() > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "MaxConstraintError");
        otherNode->SetAttribute("value", getCurrentIteration()->maxDeviation);
        otherNode->SetAttribute("description", "The maximal constraint error");
        otherResultsNode->InsertEndChild(otherNode);
    }

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "AbsoluteOptimalityGap");
    otherNode->SetAttribute("value", getAbsoluteGlobalObjectiveGap());
    otherNode->SetAttribute("description", "The absolute optimality gap");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "RelativeOptimalityGap");
    otherNode->SetAttribute("value", getRelativeGlobalObjectiveGap());
    otherNode->SetAttribute("description", "The relative optimality gap");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "PrimalDualIntegral");
    otherNode->SetAttribute("value", getPrimalDualIntegral());
    otherNode->SetAttribute("description", "The integral of the primal-dual gap function over the solution time (s)");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "AveragePrimalDualGap");
    otherNode->SetAttribute("value", getAveragePrimalDualGap());
    otherNode->SetAttribute("description", "The primal-dual integral divided by the solution time");
    otherResultsNode->InsertEndChild(otherNode);

    // The integrals against the references, only when the reference is given
    auto addReferenceIntegral = [&](const char* name, std::optional<double> value, const char* description)
    {
        if(!value)
            return;

        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", name);
        otherNode->SetAttribute("value", *value);
        otherNode->SetAttribute("description", description);
        otherResultsNode->InsertEndChild(otherNode);
    };

    addReferenceIntegral("PrimalIntegral", getPrimalIntegral(),
        "The integral of the gap function between the primal bound and its reference over the solution time (s)");
    addReferenceIntegral("AveragePrimalGap", getAveragePrimalGap(), "The primal integral divided by the solution time");
    addReferenceIntegral("DualIntegral", getDualIntegral(),
        "The integral of the gap function between the global dual bound and its reference over the solution time (s)");
    addReferenceIntegral("AverageDualGap", getAverageDualGap(), "The dual integral divided by the solution time");

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfLPProblems");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfProblemsLP);
    otherNode->SetAttribute("description", "The number of LP problems solved in the dual strategy");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfQPProblems");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfProblemsQP);
    otherNode->SetAttribute("description", "The number of QP problems solved in the dual strategy");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfFeasibleMILPProblems");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfProblemsFeasibleMILP);
    otherNode->SetAttribute("description", "The number of MILP problems solved to feasibility in the dual strategy");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfFeasibleMIQPProblems");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfProblemsFeasibleMIQP);
    otherNode->SetAttribute("description", "The number of MIQP problems solved to feasibility in the dual strategy");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfOptimalMILPProblems");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfProblemsOptimalMILP);
    otherNode->SetAttribute("description", "The number of MILP problems solved to optimality in the dual strategy");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfOptimalMIQPProblems");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfProblemsOptimalMIQP);
    otherNode->SetAttribute("description", "The number of MIQP problems solved to optimality in the dual strategy");
    otherResultsNode->InsertEndChild(otherNode);

    int totalNumberOfProblems = env->solutionStatistics.numberOfProblemsLP
        + env->solutionStatistics.numberOfProblemsFeasibleMILP + env->solutionStatistics.numberOfProblemsOptimalMILP
        + env->solutionStatistics.numberOfProblemsQP + env->solutionStatistics.numberOfProblemsFeasibleMIQP
        + env->solutionStatistics.numberOfProblemsOptimalMIQP;

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "TotalNumberOfDualProblems");
    otherNode->SetAttribute("value", totalNumberOfProblems);
    otherNode->SetAttribute("description", "The total number of problems solved in the dual strategy");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfNLPProblems");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfProblemsFixedNLP);
    otherNode->SetAttribute("description", "The number of NLP problems solved in the primal strategy");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFound");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfFoundPrimalSolutions);
    otherNode->SetAttribute("description", "The number of primal solutions found");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfSuccesfulInfeasibilityRepairsPerformed");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfSuccessfulDualRepairsPerformed);
    otherNode->SetAttribute(
        "description", "The number of sucessful infeasibility repairs performed for nonconvex problems");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfUnsuccesfulInfeasibilityRepairsPerformed");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfUnsuccessfulDualRepairsPerformed);
    otherNode->SetAttribute(
        "description", "The number of unsucessful infeasibility repairs performed for nonconvex problems");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfCutResetsPerformed");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfCutResetsPerformed);
    otherNode->SetAttribute("description",
        "The number of times the cuts of the nonconvex constraints were removed, since the infeasibility repair looped "
        "or failed");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfReductionCutStepsPerformed");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfPrimalReductionsPerformed);
    otherNode->SetAttribute("description", "The number of reduction cut steps performed for nonconvex problems");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfPrimalImprovementsAfterInfeasibilityRepair");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfPrimalImprovementsAfterInfeasibilityRepair);
    otherNode->SetAttribute("description",
        "The number of cases where the repairing of infeasibilities for nonconvex problems has directly resulted in "
        "improved primal solutions");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "NumberOfPrimalImprovementsAfterReductionCut");
    otherNode->SetAttribute("value", env->solutionStatistics.numberOfPrimalImprovementsAfterReductionCut);
    otherNode->SetAttribute("description",
        "The number of cases where the primal reduction cut has directly resulted in improved primal solutions");
    otherResultsNode->InsertEndChild(otherNode);

    auto dualSolver = static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver"));
    std::string dualSolverName;

#ifdef HAS_CPLEX
    if(dualSolver == ES_MIPSolver::Cplex)
    {
        dualSolverName = "CPLEX";
    }
#endif

#ifdef HAS_GUROBI
    if(dualSolver == ES_MIPSolver::Gurobi)
    {
        dualSolverName = "Gurobi";
    }
#endif

#ifdef HAS_CBC
    if(dualSolver == ES_MIPSolver::Cbc)
    {
        dualSolverName = "Cbc";
    }
#endif

#ifdef HAS_HIGHS
    if(dualSolver == ES_MIPSolver::Highs)
    {
        dualSolverName = "HiGHS";
    }
#endif

#ifdef HAS_SCIP
    if(dualSolver == ES_MIPSolver::SCIP)
    {
        dualSolverName = "SCIP";
    }
#endif

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "DualSolver");
    otherNode->SetAttribute("value", (dualSolverName + " " + env->dualSolver->MIPSolver->getSolverVersion()).c_str());
    otherNode->SetAttribute("description", "The dual solver used");
    otherResultsNode->InsertEndChild(otherNode);

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "FixedNLPSolver");
    otherNode->SetAttribute("value",
        (this->usedPrimalNLPSolver == ES_PrimalNLPSolver::NotUsed || this->usedPrimalNLPSolverDescription.empty()
            || env->solutionStatistics.numberOfProblemsFixedNLP == 0)
            ? "none"
            : this->usedPrimalNLPSolverDescription.c_str());
    otherNode->SetAttribute("description", "The NLP solver used for the fixed-integer NLP problems");
    otherResultsNode->InsertEndChild(otherNode);

    for(auto& S : this->primalSolutionSourceStatistics)
    {
        otherNode = osrlDocument.NewElement("other");

        switch(S.first)
        {
        case E_PrimalSolutionSource::Rootsearch:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundRootSearch");
            otherNode->SetAttribute("description", "The number of primal solutions found with root search");
            break;
        case E_PrimalSolutionSource::RootsearchFixedIntegers:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundRootSearchFixedIntegers");
            otherNode->SetAttribute(
                "description", "The number of primal solutions found with root search and fixed integers");
            break;
        case E_PrimalSolutionSource::NLPFixedIntegers:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundNLPFixedIntegers");
            otherNode->SetAttribute(
                "description", "The number of primal solutions found by solving integer-fixed NLP problems");
            break;
        case E_PrimalSolutionSource::MIPSolutionPool:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundMIPSolutionPool");
            otherNode->SetAttribute("description", "The number of primal solutions found from the MIP solution pool");
            break;
        case E_PrimalSolutionSource::LPFixedIntegers:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundLPFixedIntegers");
            otherNode->SetAttribute(
                "description", "The number of primal solutions found by solving integer-fixed LP problems");
            break;
        case E_PrimalSolutionSource::MIPCallback:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundMIPCallback");
            otherNode->SetAttribute("description", "The number of primal solutions found in MIP callbacks");
            break;
        case E_PrimalSolutionSource::InteriorPointSearch:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundInteriorPointSearch");
            otherNode->SetAttribute(
                "description", "The number of primal solutions found when searching for interior point");
            break;
        case E_PrimalSolutionSource::FeasibilityPump:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundFeasibilityPump");
            otherNode->SetAttribute("description",
                "The number of primal solutions found by solving integer-fixed NLP problems from the feasibility pump");
            break;
        case E_PrimalSolutionSource::NLPDiving:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundNLPDiving");
            otherNode->SetAttribute("description",
                "The number of primal solutions found by solving integer-fixed NLP problems from NLP diving");
            break;
        case E_PrimalSolutionSource::FeasibilityRestart:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundFeasibilityRestart");
            otherNode->SetAttribute("description",
                "The number of primal solutions found by solving integer-fixed NLP problems from the starting "
                "points of the feasibility-directed restarts");
            break;
        case E_PrimalSolutionSource::RINS:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundRINS");
            otherNode->SetAttribute(
                "description", "The number of primal solutions found by solving integer-fixed NLP problems from RINS");
            break;
        case E_PrimalSolutionSource::CenterCut:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundCenterCut");
            otherNode->SetAttribute("description",
                "The number of primal solutions found by solving integer-fixed NLP problems from the center-cut "
                "heuristic");
            break;
        default:
            otherNode->SetAttribute("name", "NumberOfPrimalSolutionsFoundOther");
            otherNode->SetAttribute("description", "The number of primal solutions found with unknown method");
            break;
        }

        otherNode->SetAttribute("value", S.second);
        otherResultsNode->InsertEndChild(otherNode);
    }

    // Add reformulation statistics
    int totalReformulations = 0;
    for(auto& [type, count] : auxiliaryVariablesIntroduced)
    {
        totalReformulations += count;
    }

    otherNode = osrlDocument.NewElement("other");
    otherNode->SetAttribute("name", "TotalNumberOfReformulations");
    otherNode->SetAttribute("value", totalReformulations);
    otherNode->SetAttribute("description", "The total number of reformulations performed");
    otherResultsNode->InsertEndChild(otherNode);

    // Add breakdown per reformulation type
    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::NonlinearObjectiveFunction); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfEpigraphReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Epigraph formulation of nonlinear objective function");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::NonlinearExpressionPartitioning); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfNonlinearExpressionPartitionings");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Nonlinear expression partitioning reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::MonomialTermsPartitioning); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfMonomialTermsPartitionings");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Monomial terms partitioning reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::SignomialTermsPartitioning); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfSignomialTermsPartitionings");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Signomial terms partitioning reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::SquareTermsPartitioning); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfSquareTermsPartitionings");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Square terms partitioning reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::ContinuousBilinear); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfContinuousBilinearReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Continuous bilinear term reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryBilinear); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfBinaryBilinearReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Binary bilinear term reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryContinuousBilinear); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfBinaryContinuousBilinearReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Binary-continuous bilinear term reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::IntegerBilinear); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfIntegerBilinearReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Integer bilinear term reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryMonomial); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfBinaryMonomialReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Binary monomial term reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryMonomialFactor); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfFactoredBinaryMonomialReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Factored binary monomial reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::AbsoluteValue); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfAbsoluteValueReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Absolute value reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::AbsoluteValueSign); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfAbsoluteValueUpperBounds");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Absolute values bounded from above with a binary");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::EigenvalueDecomposition); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfEigenvalueDecompositions");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Eigenvalue decomposition reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::LDLDecomposition); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfLDLDecompositions");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "LDL decomposition reformulations");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::LinearArgument); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfLinearArgumentReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Linear arguments of nonlinear expressions reformulated");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::QuadraticArgument); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfQuadraticArgumentReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Quadratic arguments of nonlinear expressions reformulated");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::Complementarity); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfComplementarityReformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Complementarity constraints reformulated with a binary variable");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::ComplementaritySOS1); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfComplementaritySOS1Reformulations");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Complementarity constraints reformulated as special ordered sets");
        otherResultsNode->InsertEndChild(otherNode);
    }

    if(auto count = getAuxiliaryVariableCounter(E_AuxiliaryVariableType::SpecialOrderedSet1); count > 0)
    {
        otherNode = osrlDocument.NewElement("other");
        otherNode->SetAttribute("name", "NumberOfSpecialOrderedSet1Binaries");
        otherNode->SetAttribute("value", count);
        otherNode->SetAttribute("description", "Binaries of variables in special ordered sets of type 1");
        otherResultsNode->InsertEndChild(otherNode);
    }

    generalNode->InsertFirstChild(otherResultsNode);

    osrlNode->InsertFirstChild(generalNode);

    auto jobNode = osrlDocument.NewElement("job");

    auto timingInformationNode = osrlDocument.NewElement("timingInformation");
    int numberOfTimes = 0;

    for(auto& T : env->timing->timers)
    {
        auto timeNode = osrlDocument.NewElement("time");
        timeNode->SetText(T.elapsed());
        timeNode->SetAttribute("type", T.name.c_str());
        timeNode->SetAttribute("unit", "second");
        timeNode->SetAttribute("description", T.description.c_str());
        timingInformationNode->InsertEndChild(timeNode);
        numberOfTimes++;
    }

    timingInformationNode->SetAttribute("numberOfTimes", numberOfTimes);
    jobNode->InsertEndChild(timingInformationNode);

    osrlNode->InsertEndChild(jobNode);

    auto optimizationNode = osrlDocument.NewElement("optimization");
    optimizationNode->SetAttribute("numberOfVariables", env->problem->properties.numberOfVariables);
    optimizationNode->SetAttribute("numberOfConstraints",
        env->problem->properties.numberOfNumericConstraints - env->problem->properties.numberOfAddedLinearizations);
    optimizationNode->SetAttribute("numberOfObjectives", 1);

    auto solutionNode = osrlDocument.NewElement("solution");

    int numPrimalSols = static_cast<int>(primalSolutions.size());

    int numSaveSolutions = std::min(env->settings->getSetting<int>("Output.SaveNumberOfSolutions"), numPrimalSols);

    auto statusNode = osrlDocument.NewElement("status");

    if(this->terminationReason == E_TerminationReason::AbsoluteGap
        || this->terminationReason == E_TerminationReason::RelativeGap)
    {
        statusNode->SetAttribute("type", "globallyOptimal");
        statusNode->SetAttribute("description", "Solved to global optimality");

        statusNode->SetAttribute("numberOfSubstatuses", 1);

        auto substatusNode = osrlDocument.NewElement("substatus");
        substatusNode->SetAttribute("type", "stoppedByBounds");
        substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
        statusNode->InsertFirstChild(substatusNode);
    }
    else if(this->terminationReason == E_TerminationReason::ConstraintTolerance)
    {
        statusNode->SetAttribute("type", "locallyOptimal");
        statusNode->SetAttribute("description", "Solved to local optimality");

        statusNode->SetAttribute("numberOfSubstatuses", 1);

        auto substatusNode = osrlDocument.NewElement("substatus");
        substatusNode->SetAttribute("type", "stoppedByBounds");
        substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
        statusNode->InsertFirstChild(substatusNode);
    }
    else if(hasPrimalSolution())
    {
        statusNode->SetAttribute("type", "feasible");
        statusNode->SetAttribute("description", "Feasible solution found");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "other");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }
    }
    else if(this->terminationReason == E_TerminationReason::InfeasibleProblem)
    {
        statusNode->SetAttribute("type", "infeasible");
        statusNode->SetAttribute("description", "No solution found since the problem is infeasible");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "other");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }
    }
    else if(this->terminationReason == E_TerminationReason::UnboundedProblem)
    {
        statusNode->SetAttribute("type", "unbounded");
        statusNode->SetAttribute("description", "No solution found since dual problem is unbounded");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "other");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }
    }
    else if(this->terminationReason == E_TerminationReason::ObjectiveStagnation)
    {
        statusNode->SetAttribute("type", "other");
        statusNode->SetAttribute("description", "No solution found");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "stoppedByLimit");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }
    }
    else if(this->terminationReason == E_TerminationReason::NoDualCutsAdded)
    {
        statusNode->SetAttribute("type", "other");
        statusNode->SetAttribute("description", "No solution found");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "stoppedByLimit");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }
    }
    else if(this->terminationReason == E_TerminationReason::IterationLimit)
    {
        statusNode->SetAttribute("type", "other");
        statusNode->SetAttribute("description", "No solution found");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "stoppedByLimit");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }
    }
    else if(this->terminationReason == E_TerminationReason::TimeLimit)
    {
        statusNode->SetAttribute("type", "other");
        statusNode->SetAttribute("description", "No solution found");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "stoppedByLimit");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }
    }
    else if(this->terminationReason == E_TerminationReason::NumericIssues)
    {
        statusNode->SetAttribute("type", "error");
        statusNode->SetAttribute("description", "No solution found since an error occured");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "stoppedByLimit");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }
    }
    else if(this->terminationReason == E_TerminationReason::UserAbort)
    {
        statusNode->SetAttribute("type", "other");
        statusNode->SetAttribute("description", "No solution found due to user abort");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "stoppedByLimit");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }
    }
    else if(this->terminationReason == E_TerminationReason::Error)
    {
        statusNode->SetAttribute("type", "error");
        statusNode->SetAttribute("description", "No solution found since an error occured");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "stoppedByLimit");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }
    }
    else
    {
        statusNode->SetAttribute("type", "other");
        statusNode->SetAttribute("description", "Unknown return code obtained from solver");

        if(terminationReasonDescription != "")
        {
            statusNode->SetAttribute("numberOfSubstatuses", 1);

            auto substatusNode = osrlDocument.NewElement("substatus");
            substatusNode->SetAttribute("type", "stoppedByLimit");
            substatusNode->SetAttribute("description", terminationReasonDescription.c_str());
            statusNode->InsertFirstChild(substatusNode);
        }

        env->output->outputError(
            fmt::format(" Unknown return code {} obtained from solver.", static_cast<int>(this->terminationReason)));
    }

    if(auto convexityDescription = getUserSpecifiedConvexityDescription(); convexityDescription != "")
    {
        std::string description = statusNode->Attribute("description") ? statusNode->Attribute("description") : "";
        description += (description == "") ? convexityDescription : ". " + convexityDescription;
        statusNode->SetAttribute("description", description.c_str());
    }

    solutionNode->InsertFirstChild(statusNode);

    for(int i = 0; i < numSaveSolutions; i++)
    {
        if(i > 0)
        {
            solutionNode = osrlDocument.NewElement("solution");
            statusNode = osrlDocument.NewElement("status");
            statusNode->SetAttribute("type", "feasible");
            statusNode->SetAttribute("description", "Additional primal solution");
            solutionNode->InsertFirstChild(statusNode);
        }

        auto objectivesNode = osrlDocument.NewElement("objectives");

        auto objectiveValueNode = osrlDocument.NewElement("values");
        objectiveValueNode->SetAttribute("numberOfObj", 1);

        auto objectiveSolutionNode = osrlDocument.NewElement("obj");
        objectiveSolutionNode->SetAttribute("idx", -1);
        // SetText writes a double with all significant digits, while std::to_string has six decimals
        objectiveSolutionNode->SetText(primalSolutions.at(i).objValue);
        objectiveValueNode->InsertFirstChild(objectiveSolutionNode);

        objectivesNode->InsertFirstChild(objectiveValueNode);
        solutionNode->InsertFirstChild(objectivesNode);

        auto variablesNode = osrlDocument.NewElement("variables");

        auto variableValueNode = osrlDocument.NewElement("values");
        variableValueNode->SetAttribute("numberOfVar", (int)primalSolutions.at(i).point.size());

        for(size_t j = 0; j < primalSolutions.at(i).point.size(); j++)
        {
            auto variableSolutionNode = osrlDocument.NewElement("var");
            variableSolutionNode->SetAttribute("idx", (int)j);
            variableSolutionNode->SetAttribute("name", env->problem->allVariables.at(j)->name.c_str());
            variableSolutionNode->SetText(primalSolutions.at(i).point.at(j));
            variableValueNode->InsertEndChild(variableSolutionNode);
        }

        variablesNode->InsertFirstChild(variableValueNode);
        solutionNode->InsertFirstChild(variablesNode);

        auto constraintsNode = osrlDocument.NewElement("constraints");

        auto dualValuesNode = osrlDocument.NewElement("dualValues");
        dualValuesNode->SetAttribute("numberOfCon", (int)env->problem->properties.numberOfNumericConstraints);

        for(size_t j = 0; j < env->problem->numericConstraints.size(); j++)
        {
            auto dualValueNode = osrlDocument.NewElement("con");
            dualValueNode->SetAttribute("idx", (int)j);
            dualValueNode->SetAttribute("name", env->problem->numericConstraints.at(j)->name.c_str());
            dualValueNode->SetText(env->problem->numericConstraints.at(j)
                    ->calculateNumericValue(primalSolutions.at(i).point)
                    .normalizedValue);
            dualValuesNode->InsertEndChild(dualValueNode);
        }

        constraintsNode->InsertFirstChild(dualValuesNode);
        solutionNode->InsertFirstChild(constraintsNode);

        optimizationNode->InsertEndChild(solutionNode);
    }

    // Without a primal solution, e.g., for an infeasible problem, a solution element only has the status
    if(numSaveSolutions == 0)
        optimizationNode->InsertEndChild(solutionNode);

    // The number of solution elements written, as in the OSrL schema
    optimizationNode->SetAttribute("numberOfSolutions", std::max(numSaveSolutions, 1));

    osrlNode->InsertEndChild(optimizationNode);

    XMLPrinter printer;
    osrlDocument.Print(&printer);

    return (printer.CStr());
}

std::string Results::getResultsTrace()
{
    std::stringstream ss;
    ss << env->problem->name << ",";

    if(env->problem->properties.isLPProblem)
        ss << "LP";
    else if(env->problem->properties.isMILPProblem)
        ss << "MIP";
    else if(env->problem->properties.isQPProblem)
        ss << "QCP";
    else if(env->problem->properties.isQCQPProblem)
        ss << "QCP";
    else if(env->problem->properties.isMIQPProblem)
        ss << "MIQCP";
    else if(env->problem->properties.isMIQCQPProblem)
        ss << "MIQCP";
    else if(env->problem->properties.isNLPProblem)
        ss << "NLP";
    else if(env->problem->properties.isMINLPProblem)
        ss << "MINLP";
    else
        ss << "UNKNOWN";

    ss << ",";
    ss << "SHOT"
       << ",";

    // The NLP solver is created when the primal strategy is set up, so it is only stated if an NLP problem was solved
    switch(
        env->solutionStatistics.numberOfProblemsFixedNLP == 0 ? ES_PrimalNLPSolver::NotUsed : this->usedPrimalNLPSolver)
    {
    case(ES_PrimalNLPSolver::NotUsed):
        ss << "NONE";
        break;
    case(ES_PrimalNLPSolver::GAMS):
        ss << this->usedPrimalGAMSNLPSolver;
        break;
    case ES_PrimalNLPSolver::Conopt:
        ss << "CONOPT";
        break;
    case(ES_PrimalNLPSolver::Ipopt):
        ss << "Ipopt";
        break;
    case(ES_PrimalNLPSolver::SHOT):
        ss << "SHOT";
        break;
    case(ES_PrimalNLPSolver::Uno):
        ss << "Uno";
        break;
    default:
        ss << "NONE";
        break;
    }

    ss << ",";

    switch(static_cast<ES_MIPSolver>(this->usedMIPSolver))
    {
    case(ES_MIPSolver::Cplex):
        ss << "CPLEX";
        break;
    case(ES_MIPSolver::Gurobi):
        ss << "GUROBI";
        break;
    case(ES_MIPSolver::Cbc):
        ss << "CBC";
        break;
    case(ES_MIPSolver::Highs):
        ss << "HIGHS";
        break;
    case(ES_MIPSolver::SCIP):
        ss << "SCIP";
        break;
    default:
        ss << "NONE";
        break;
    }

    ss << ",";

    ss << Utilities::toStringFormat(Utilities::getJulianFractionalDate(), "{:.5f}", false);
    ss << ",";
    ss << (env->problem->objectiveFunction->properties.isMinimize ? "0" : "1") << ",";
    ss << env->problem->properties.numberOfNumericConstraints - env->problem->properties.numberOfAddedLinearizations
       << ",";
    ss << env->problem->properties.numberOfVariables << ",";
    ss << env->problem->properties.numberOfDiscreteVariables << ",";

    ss << '0' << ","; // TODO: Number of nonzeroes
    ss << '0' << ","; // TODO: Number of nonlinear nonzeroes
    ss << "1"
       << ",";

    std::string solverStatus = "";
    std::string modelStatus = "";

    // set solve status
    switch(this->terminationReason)
    {
    case E_TerminationReason::IterationLimit:
    case E_TerminationReason::ObjectiveStagnation:
    case E_TerminationReason::NoDualCutsAdded:
        solverStatus = "2";
        break;
    case E_TerminationReason::TimeLimit:
        solverStatus = "3";
        break;
    case E_TerminationReason::UserAbort:
        solverStatus = "8";
        break;
    case E_TerminationReason::InfeasibleProblem:
    case E_TerminationReason::UnboundedProblem:
    case E_TerminationReason::ConstraintTolerance:
    case E_TerminationReason::AbsoluteGap:
    case E_TerminationReason::RelativeGap:
        solverStatus = "1";
        break;
    case E_TerminationReason::Error:
    case E_TerminationReason::NumericIssues:
        solverStatus = "10";
        break;
    case E_TerminationReason::NotTerminated:
        solverStatus = "1";
        break;
    }

    // set model status
    switch(this->getModelReturnStatus())
    {
    /* case E_ModelReturnStatus::OptimalLocal:
        modelStatus = "2";
        break;*/
    case E_ModelReturnStatus::OptimalGlobal:
        modelStatus = "1";
        break;
    case E_ModelReturnStatus::FeasibleSolution:
        modelStatus = (env->problem->properties.isDiscrete) ? "8" : "7";
        break;
    case E_ModelReturnStatus::InfeasibleLocal:
        modelStatus = "5";
        break;
    case E_ModelReturnStatus::InfeasibleGlobal:
        modelStatus = "4";
        break;
    case E_ModelReturnStatus::Unbounded:
        modelStatus = "3";
        break;
    case E_ModelReturnStatus::UnboundedNoSolution:
        modelStatus = "18";
        break;
    case E_ModelReturnStatus::NoSolutionReturned:
        modelStatus = "14";
        break;
    case E_ModelReturnStatus::ErrorUnknown:
        modelStatus = "12";
        break;
    case E_ModelReturnStatus::NotSet:
    case E_ModelReturnStatus::ErrorNoSolution:
        modelStatus = "13";
    };

    ss << modelStatus << ",";
    ss << solverStatus << ",";

    ss << std::setprecision(std::numeric_limits<double>::digits10 + 1);
    ss << this->getPrimalBound() << ",";
    ;
    ss << this->getGlobalDualBound() << ",";
    ;
    ss << env->timing->getElapsedTime("Total") << ",";
    ss << env->solutionStatistics.numberOfIterations << ",";
    ss << "0"
       << ",";
    ss << env->solutionStatistics.numberOfExploredNodes << ",";
    ss << "#";

    return (ss.str());
}

std::string Results::getResultsSol()
{
    std::string status = "";
    std::string description = "";

    if(this->terminationReason == E_TerminationReason::AbsoluteGap
        || this->terminationReason == E_TerminationReason::RelativeGap)
    {
        status = "0";
        description = "Solved to global optimality";
    }
    // AMPL reserves 400-499 for stopping at a limit. MathOptInterface reads "time limit, feasible solution" in the
    // message as a time limit with a feasible point, but other limits in 400-499 lose the point, so they are given as
    // 100-199, i.e., solved but with something that may be wrong
    else if(this->hasPrimalSolution() && this->terminationReason == E_TerminationReason::TimeLimit)
    {
        status = "400";
        description = "Time limit, feasible solution found";
    }
    else if(this->hasPrimalSolution() && this->terminationReason == E_TerminationReason::ConstraintTolerance)
    {
        status = "100";
        description = "Solved to local optimality";
    }
    else if(this->hasPrimalSolution() && this->terminationReason == E_TerminationReason::IterationLimit)
    {
        status = "101";
        description = "Iteration limit reached, feasible solution found";
    }
    else if(this->hasPrimalSolution() && this->terminationReason == E_TerminationReason::UserAbort)
    {
        status = "102";
        description = "User abort, feasible solution found";
    }
    else if(this->hasPrimalSolution()
        && (this->terminationReason == E_TerminationReason::Error
            || this->terminationReason == E_TerminationReason::NumericIssues))
    {
        status = "103";
        description = "Error occurred, feasible solution found";
    }
    else if(this->hasPrimalSolution())
    {
        status = "104";
        description = "Feasible solution found, optimality not guaranteed";
    }
    else if(this->terminationReason == E_TerminationReason::InfeasibleProblem)
    {
        status = "200";
        description = "No solution found since the problem is infeasible";
    }
    else if(this->terminationReason == E_TerminationReason::UnboundedProblem)
    {
        status = "300";
        description = "No solution found since dual problem is unbounded";
    }
    else if(this->terminationReason == E_TerminationReason::ObjectiveStagnation)
    {
        status = "400";
        description = "No solution found";
    }
    else if(this->terminationReason == E_TerminationReason::NoDualCutsAdded)
    {
        status = "400";
        description = "No solution found";
    }
    else if(this->terminationReason == E_TerminationReason::IterationLimit)
    {
        status = "400";
        description = "No solution found";
    }
    else if(this->terminationReason == E_TerminationReason::TimeLimit)
    {
        status = "400";
        description = "No solution found";
    }
    else if(this->terminationReason == E_TerminationReason::NumericIssues)
    {
        status = "500";
        description = "No solution found since an error occured";
    }
    else if(this->terminationReason == E_TerminationReason::UserAbort)
    {
        status = "600";
        description = "No solution found due to user abort";
    }
    else if(this->terminationReason == E_TerminationReason::Error)
    {
        status = "500";
        description = "No solution found since an error occured";
    }
    else
    {
        status = "500";
        description = "No solution found since an error occured";
    }

    std::stringstream ss;

    // The lines before the empty line form the solve message, which AMPL shows as solve_message; the first line is
    // kept as "<solver> <version>: <description>" since that is what interfaces parse the status from
    ss << fmt::format("SHOT {}.{}.{}{}: {}\n", SHOT_VERSION_MAJOR, SHOT_VERSION_MINOR, SHOT_VERSION_PATCH,
        SHOT_VERSION_SUFFIX, description);

    auto getClassification = [](ProblemPtr problem)
    {
        std::string classification = problem ? problem->properties.getClassification() : "";
        return (classification.empty() ? std::string("unknown") : classification);
    };

    ss << fmt::format("Original problem: {}\n", getClassification(env->problem));
    ss << fmt::format("Reformulated problem: {}\n", getClassification(env->reformulatedProblem));

    std::string MIPSolverName;

    switch(this->usedMIPSolver)
    {
    case(ES_MIPSolver::Cplex):
        MIPSolverName = "CPLEX";
        break;
    case(ES_MIPSolver::Gurobi):
        MIPSolverName = "Gurobi";
        break;
    case(ES_MIPSolver::Cbc):
        MIPSolverName = "Cbc";
        break;
    case(ES_MIPSolver::Highs):
        MIPSolverName = "HiGHS";
        break;
    case(ES_MIPSolver::SCIP):
        MIPSolverName = "SCIP";
        break;
    default:
        break;
    }

    if(MIPSolverName.empty() || !env->dualSolver || !env->dualSolver->MIPSolver)
        ss << "MIP solver: none\n";
    else
        ss << fmt::format("MIP solver: {} {}\n", MIPSolverName, env->dualSolver->MIPSolver->getSolverVersion());

    // The NLP solver is created when the primal strategy is set up, so it is only stated if an NLP problem was solved
    ss << fmt::format("NLP solver: {}\n",
        (this->usedPrimalNLPSolver == ES_PrimalNLPSolver::NotUsed || this->usedPrimalNLPSolverDescription.empty()
            || env->solutionStatistics.numberOfProblemsFixedNLP == 0)
            ? "none"
            : this->usedPrimalNLPSolverDescription);

    ss << "\nOptions\n";

    ss << env->settings->getSetting<std::string>("ModelingSystem.AMPL.OptionsHeader");

    // The number of variable values is zero if there is no solution, so that no point is loaded by the interface
    ss << fmt::format("{0}\n{1}\n{2}\n{3}\n",
        env->settings->getSetting<int>("ModelingSystem.AMPL.NumberOfOriginalConstraints"), 0,
        env->problem->properties.numberOfVariables, this->primalSolution.size());

    for(auto const& V : this->primalSolution)
        ss << fmt::format("{}\n", V);

    ss << fmt::format("objno 0 {}", status);

    return (ss.str());
}

void Results::createIteration()
{
    iterations.push_back(std::make_shared<Iteration>(env));
    env->solutionStatistics.numberOfIterations++;
}

IterationPtr Results::getCurrentIteration() { return (iterations.back()); }

IterationPtr Results::getPreviousIteration()
{
    if(getNumberOfIterations() > 1)
        return (iterations[getNumberOfIterations() - 2]);
    else
        throw Exception("Only one iteration!");
}

int Results::getNumberOfIterations() { return (static_cast<int>(iterations.size())); }

double Results::getPrimalBound()
{
    if(!std::isnan(this->currentPrimalBound))
        return (this->currentPrimalBound);
    // Before a problem has been set, e.g., when the results are asked for before setProblem()
    else if(!env->problem || !env->problem->objectiveFunction)
        return (SHOT_DBL_MAX);
    else if(env->problem->objectiveFunction->direction == E_ObjectiveFunctionDirection::Minimize)
        return (SHOT_DBL_MAX);
    else
        return (SHOT_DBL_MIN);
}

void Results::setPrimalBound(double value, bool resetStagnationCounters, std::optional<E_PrimalSolutionSource> source)
{
    const double previousPrimalBound = currentPrimalBound;
    const double previousDualBound = currentDualBound;
    const double previousGlobalDualBound = globalDualBound;

    this->currentPrimalBound = value;

    bool isMinimize = env->problem->objectiveFunction->direction == E_ObjectiveFunctionDirection::Minimize;

    // The optimal value lies between the dual and the primal bound, so a primal bound can only pass the dual
    // bound by numerical error, and the dual bound is then set to it. A primal bound that has passed it by more
    // comes from a feasible solution the dual bound excluded, so that bound was never one for the problem. It is
    // still set to the primal bound to keep the two consistent, but since that closes the objective gap and the
    // solution is reported as optimal, it is reported.
    double crossoverTolerance = 1e-10 * std::max(1.0, std::abs(value));

    auto hasPassed = [&isMinimize](double primalBound, double dualBound)
    { return (isMinimize ? (primalBound < dualBound) : (primalBound > dualBound)); };

    if(hasPassed(value, this->currentDualBound))
    {
        if(hasPassed(value,
               isMinimize ? this->currentDualBound - crossoverTolerance : this->currentDualBound + crossoverTolerance))
        {
            env->output->outputDebug(
                fmt::format("        Dual bound {} set to the primal bound {}, which has passed it.",
                    this->currentDualBound, value));
        }

        // A dual bound that is regarded as global, e.g., for a convex problem, should only be passed within the
        // objective gap tolerances, so passing it by more is an error that closing the gap would hide
        double passedBy = std::abs(value - this->currentDualBound);

        if(solutionIsGlobal && !hasPrimalBoundPassedGlobalDualBound
            && passedBy > env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute")
            && passedBy / (1e-10 + std::abs(value))
                > env->settings->getSetting<double>("Termination.ObjectiveGap.Relative"))
        {
            hasPrimalBoundPassedGlobalDualBound = true;

            env->output->outputWarning(
                fmt::format("        The primal bound {} has passed the dual bound {} by more than the objective gap "
                            "tolerances, so the dual bound is not valid.",
                    value, this->currentDualBound));
            env->output->addReportedWarning(E_WarningType::InvalidDualBound);
        }

        this->currentDualBound = value;
    }

    // The global dual bound is capped whether or not the dual problem is still a relaxation of the original
    // problem, since a primal bound comes from a point that is feasible in it either way, and a global dual bound
    // that a feasible solution has passed is reported together with a negative objective gap
    if(hasPassed(value, this->globalDualBound))
        this->globalDualBound = value;

    if(env->problem->objectiveFunction->properties.isMinimize)
    {
        if(value < env->dualSolver->cutOffToUse)
        {
            env->dualSolver->cutOffToUse = value;
            env->dualSolver->useCutOff = true;
        }
    }
    else
    {
        if(value > env->dualSolver->cutOffToUse)
        {
            env->dualSolver->cutOffToUse = value;
            env->dualSolver->useCutOff = true;
        }
    }

    if(resetStagnationCounters)
    {
        env->solutionStatistics.numberOfIterationsWithPrimalStagnation = 0;
        env->solutionStatistics.lastIterationWithSignificantPrimalUpdate = getNumberOfIterations() - 1;
        env->solutionStatistics.numberOfPrimalReductionCutsUpdatesWithoutEffect = 0;
        env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate = 0;
        env->solutionStatistics.numberOfCutResetsSinceLastPrimalUpdate = 0;
    }

    notifyBoundsUpdated(previousPrimalBound, previousDualBound, previousGlobalDualBound, source);
}

double Results::getCurrentDualBound() { return (this->currentDualBound); }

double Results::getGlobalDualBound() { return (globalDualBound); }

void Results::setDualBound(double value, bool forceGlobal)
{
    const double previousPrimalBound = currentPrimalBound;
    const double previousDualBound = currentDualBound;
    const double previousGlobalDualBound = globalDualBound;

    double primalBound = this->getPrimalBound();
    bool isMinimize = env->problem->objectiveFunction->direction == E_ObjectiveFunctionDirection::Minimize;

    // The optimal value lies between the dual and the primal bound, so a valid dual bound can only pass the primal
    // bound by numerical error, and it is then used as the primal bound. A value that has passed it by more is not
    // a bound for the problem, and using it would close the objective gap by force, so it is ignored.
    double crossoverTolerance = 1e-10 * std::max(1.0, std::abs(primalBound));

    if(isMinimize ? (value > primalBound) : (value < primalBound))
    {
        if(isMinimize ? (value <= primalBound + crossoverTolerance) : (value >= primalBound - crossoverTolerance))
        {
            value = primalBound;
        }
        else
        {
            env->output->outputDebug(fmt::format(
                "        Dual bound {} ignored since it has passed the primal bound {}.", value, primalBound));
            return;
        }
    }

    this->currentDualBound = value;

    // A bound that is valid although the dual problem is not a relaxation, e.g. from convex bounding, does not make the
    // dual problem a relaxation again, so its later bounds, e.g. from being infeasible with a cutoff, are not global
    if(this->solutionIsGlobal || forceGlobal)
    {
        this->globalDualBound = value;

        if(auto reference = getReferenceSolution(env))
            reference->checkDualBound(env, value);
    }

    env->solutionStatistics.numberOfIterationsWithDualStagnation = 0;

    env->solutionStatistics.lastIterationWithSignificantDualUpdate = getNumberOfIterations() - 1;

    notifyBoundsUpdated(previousPrimalBound, previousDualBound, previousGlobalDualBound);
}

void Results::resetDualBounds(bool resetGlobal)
{
    const double previousPrimalBound = currentPrimalBound;
    const double previousDualBound = currentDualBound;
    const double previousGlobalDualBound = globalDualBound;
    const bool isMinimization = env->problem->objectiveFunction->properties.isMinimize;

    currentDualBound = isMinimization ? SHOT_DBL_MIN : SHOT_DBL_MAX;
    if(resetGlobal)
        globalDualBound = currentDualBound;

    notifyBoundsUpdated(previousPrimalBound, previousDualBound, previousGlobalDualBound);
}

void Results::notifyBoundsUpdated(double previousPrimalBound, double previousDualBound, double previousGlobalDualBound,
    std::optional<E_PrimalSolutionSource> primalSource)
{
    // Also the bounds from before the first iteration are recorded, e.g., a dual bound from bound tightening
    if(env->timing)
    {
        boundHistory.record(env->timing->getElapsedTime("Total"), currentPrimalBound, globalDualBound, currentDualBound,
            getNumberOfIterations(), primalSource);
        warnOfPassedReferences();
    }

    // setProblem() initializes the bounds before the first iteration. That is not a solve event.
    if(getNumberOfIterations() == 0 || !env->callbacks || !env->callbacks->isActive(E_CallbackLocation::BoundsUpdated))
        return;

    auto context
        = std::make_shared<BoundsUpdatedContext>(env, previousPrimalBound, previousDualBound, previousGlobalDualBound);
    if(context->hasChanged())
        env->callbacks->invoke(*context);
    context->invalidate();
}

double Results::getAbsoluteGlobalObjectiveGap()
{
    if(std::abs(getGlobalDualBound()) == SHOT_DBL_MAX || std::abs(getPrimalBound()) == SHOT_DBL_MAX)
        return SHOT_DBL_MAX;
    return std::abs(getGlobalDualBound() - getPrimalBound());
}

double Results::getRelativeGlobalObjectiveGap()
{
    if(std::abs(getGlobalDualBound()) == SHOT_DBL_MAX || std::abs(getPrimalBound()) == SHOT_DBL_MAX)
        return SHOT_DBL_MAX;
    return std::abs(getGlobalDualBound() - getPrimalBound()) / ((1e-10) + std::abs(getPrimalBound()));
}

double Results::getAbsoluteCurrentObjectiveGap()
{
    if(std::abs(getCurrentDualBound()) == SHOT_DBL_MAX || std::abs(getPrimalBound()) == SHOT_DBL_MAX)
        return SHOT_DBL_MAX;
    return std::abs(getCurrentDualBound() - getPrimalBound());
}

double Results::getRelativeCurrentObjectiveGap()
{
    if(std::abs(getCurrentDualBound()) == SHOT_DBL_MAX || std::abs(getPrimalBound()) == SHOT_DBL_MAX)
        return SHOT_DBL_MAX;
    return std::abs(getCurrentDualBound() - getPrimalBound()) / ((1e-10) + std::abs(getPrimalBound()));
}

double Results::getPrimalDualIntegralTime()
{
    if(boundHistory.isFinished() || !env->timing)
        return (boundHistory.getEndTime());

    return (std::max(env->timing->getElapsedTime("Total"), boundHistory.getEndTime()));
}

double Results::getPrimalDualIntegral() { return (boundHistory.getPrimalDualIntegral(getPrimalDualIntegralTime())); }

double Results::getAveragePrimalDualGap()
{
    // The time is read once, since the integral and the time would otherwise be at different times while the solution
    // process runs
    return (getAveragePrimalDualGap(getPrimalDualIntegralTime()));
}

double Results::getAveragePrimalDualGap(double integralTime)
{
    if(integralTime <= 0.0)
        return (boundHistory.getCurrentGap());

    // The gap is at most 1, but the integral is a sum over the intervals between the bounds, which can exceed the time
    // by rounding
    return (std::min(1.0, boundHistory.getPrimalDualIntegral(integralTime) / integralTime));
}

void Results::setBoundHistoryReferences()
{
    // A reference is given by a finite value of its setting
    auto getReference = [this](const std::string& name) -> std::optional<double>
    {
        double value = env->settings->getSetting<double>(name);

        if(std::abs(value) >= SHOT_DBL_MAX)
            return (std::nullopt);

        return (value);
    };

    auto primalReference = getReference("Output.BoundHistory.ReferencePrimalBound");

    if(!primalReference)
    {
        if(auto referenceSolution = getReferenceSolution(env); referenceSolution && referenceSolution->isActive())
            primalReference = referenceSolution->getObjectiveValue();
    }

    // A best known objective value is the optimal value only if a dual bound meets it, so it is never used as the
    // reference of the dual bound
    auto dualReference = getReference("Output.BoundHistory.ReferenceDualBound");

    bool isMinimization
        = !env->problem || !env->problem->objectiveFunction || env->problem->objectiveFunction->properties.isMinimize;

    boundHistory.setReferences(primalReference, dualReference, isMinimization);

    hasWarnedOfPassedPrimalReference = false;
    hasWarnedOfPassedDualReference = false;
    hasWarnedOfDualBoundPastPrimalReference = false;
    warnOfPassedReferences();
}

void Results::warnOfPassedReferences()
{
    if(boundHistory.hasPrimalBoundPassedPrimalReference() && !hasWarnedOfPassedPrimalReference)
    {
        hasWarnedOfPassedPrimalReference = true;
        env->output->outputWarning(
            fmt::format("        The primal bound {} is better than the reference primal bound {}, "
                        "so the reference is not optimal and its gap counts as 0.",
                currentPrimalBound, *boundHistory.getPrimalReference()));
    }

    if(boundHistory.hasDualBoundPassedDualReference() && !hasWarnedOfPassedDualReference)
    {
        hasWarnedOfPassedDualReference = true;
        env->output->outputWarning(
            fmt::format("        The global dual bound {} is past the reference dual bound {}, so "
                        "either the reference or the dual bound is wrong, and its gap counts "
                        "as 0.",
                globalDualBound, *boundHistory.getDualReference()));
    }

    if(boundHistory.hasDualBoundPassedPrimalReference() && !hasWarnedOfDualBoundPastPrimalReference)
    {
        hasWarnedOfDualBoundPastPrimalReference = true;
        env->output->outputWarning(
            fmt::format("        The global dual bound {} is past the reference primal bound {}, so "
                        "either the dual bound is not valid or the reference is not the value "
                        "of a feasible solution.",
                globalDualBound, *boundHistory.getPrimalReference()));
    }
}

std::optional<double> Results::getPrimalIntegral()
{
    return (boundHistory.getPrimalIntegral(getPrimalDualIntegralTime()));
}

std::optional<double> Results::getAveragePrimalGap() { return (getAveragePrimalGap(getPrimalDualIntegralTime())); }

std::optional<double> Results::getAveragePrimalGap(double integralTime)
{
    auto integral = boundHistory.getPrimalIntegral(integralTime);

    if(!integral || integralTime <= 0.0)
        return (boundHistory.getCurrentPrimalReferenceGap());

    return (std::min(1.0, *integral / integralTime));
}

std::optional<double> Results::getDualIntegral() { return (boundHistory.getDualIntegral(getPrimalDualIntegralTime())); }

std::optional<double> Results::getAverageDualGap() { return (getAverageDualGap(getPrimalDualIntegralTime())); }

std::optional<double> Results::getAverageDualGap(double integralTime)
{
    auto integral = boundHistory.getDualIntegral(integralTime);

    if(!integral || integralTime <= 0.0)
        return (boundHistory.getCurrentDualReferenceGap());

    return (std::min(1.0, *integral / integralTime));
}

bool Results::isDualBoundIntegralReliable()
{
    return (!hasPrimalBoundPassedGlobalDualBound && !boundHistory.hasDualBoundPassedPrimalReference());
}

std::string Results::getBoundHistoryCSV()
{
    bool isMinimization
        = !env->problem || !env->problem->objectiveFunction || env->problem->objectiveFunction->properties.isMinimize;
    double missingPrimalBound
        = isMinimization ? std::numeric_limits<double>::infinity() : -std::numeric_limits<double>::infinity();

    auto toText = [](double value, double missing)
    {
        if(std::isnan(value) || std::abs(value) >= SHOT_DBL_MAX)
            value = missing;

        if(std::isinf(value))
            return (std::string(value > 0 ? "inf" : "-inf"));

        return (fmt::format("{}", value));
    };

    std::string csv = "time,primalBound,globalDualBound,currentDualBound,iteration,gap,integral,primalSource,"
                      "primalGap,primalIntegral,dualGap,dualIntegral\n";

    auto primalReference = boundHistory.getPrimalReference();
    auto dualReference = boundHistory.getDualReference();

    double integral = 0.0;
    double primalIntegral = 0.0;
    double dualIntegral = 0.0;
    double previousTime = 0.0;
    double previousGap = 1.0;
    double previousPrimalGap = 1.0;
    double previousDualGap = 1.0;

    // The integrals are summed in the same order as in BoundHistory, so that the last row has their values
    // The source of the primal solution is empty where the primal bound did not change, and in the last row
    // The gaps to the references and their integrals are empty without a reference
    auto addRow = [&](double rowTime, double primalBound, double globalDual, double currentDual, int iteration,
                      std::optional<E_PrimalSolutionSource> primalSource)
    {
        integral += previousGap * (rowTime - previousTime);
        primalIntegral += previousPrimalGap * (rowTime - previousTime);
        dualIntegral += previousDualGap * (rowTime - previousTime);
        previousTime = rowTime;
        previousGap = BoundHistory::getGapFunctionValue(primalBound, globalDual);

        std::string primalColumns = ",";
        std::string dualColumns = ",";

        if(primalReference)
        {
            previousPrimalGap = BoundHistory::getPrimalReferenceGap(primalBound, *primalReference, isMinimization);
            primalColumns = fmt::format("{},{}", previousPrimalGap, primalIntegral);
        }

        if(dualReference)
        {
            previousDualGap = BoundHistory::getDualReferenceGap(globalDual, *dualReference, isMinimization);
            dualColumns = fmt::format("{},{}", previousDualGap, dualIntegral);
        }

        csv += fmt::format("{},{},{},{},{},{},{},{},{},{}\n", rowTime, toText(primalBound, missingPrimalBound),
            toText(globalDual, -missingPrimalBound), toText(currentDual, -missingPrimalBound), iteration, previousGap,
            integral, primalSource ? BoundHistory::getPrimalSourceName(*primalSource) : "", primalColumns, dualColumns);
    };

    for(auto& E : boundHistory.getEvents())
        addRow(E.time, E.primalBound, E.globalDualBound, E.currentDualBound, E.iteration, E.primalSource);

    addRow(getPrimalDualIntegralTime(), currentPrimalBound, globalDualBound, currentDualBound, getNumberOfIterations(),
        std::nullopt);

    return (csv);
}

std::string Results::getSolveTrace(const std::string& fileName, double timeFrequency)
{
    auto isMissing = [](double value) { return (std::isnan(value) || std::abs(value) >= SHOT_DBL_MAX); };

    std::string instanceName = env->problem ? env->problem->name : "";

    std::string trace = fmt::format("* solvetrace file {}: ID = SHOT Instance = {}\n", fileName, instanceName);
    trace += "* fields are lineNum, seriesID, node, seconds, bestFound, bestBound\n";

    int lineNumber = 1;

    // The bounds are written with the shortest text that gives the same value, as in bounds.csv, so that a change of
    // the primal bound in the last digits does not give an incumbent line with the same value as the one before it
    auto addLine = [&](char seriesID, long long nodes, double lineTime, double primalBound, double dualBound)
    {
        trace += fmt::format("{}, {}, {}, {:g}, {}, {}\n", lineNumber, seriesID, nodes, lineTime,
            isMissing(primalBound) ? "na" : fmt::format("{}", primalBound),
            isMissing(dualBound) ? "na" : fmt::format("{}", dualBound));
        lineNumber++;
    };

    // The nodes explored in the iterations before an iteration, since the nodes of an iteration are counted when its
    // MIP problem has been solved
    std::vector<std::pair<int, long long>> nodesBeforeIteration;
    long long nodeCount = 0;

    for(auto& I : iterations)
    {
        nodesBeforeIteration.emplace_back(I->iterationNumber, nodeCount);
        nodeCount += std::max(0, I->numberOfExploredNodes);
    }

    auto getNodes = [&nodesBeforeIteration, nodeCount](int iteration)
    {
        for(auto& [number, nodes] : nodesBeforeIteration)
        {
            if(number >= iteration)
                return (nodes);
        }

        return (nodeCount);
    };

    auto& events = boundHistory.getEvents();
    double endTime = getPrimalDualIntegralTime();

    // The bounds are constant between the changes, so the lines at a time frequency have the bounds of the last
    // change before them
    double startTime = events.empty() ? endTime : events.front().time;
    double nextTime = startTime + timeFrequency;

    auto addTimeLines = [&](double untilTime, const BoundHistoryEvent& lastEvent)
    {
        if(timeFrequency <= 0.0)
            return;

        for(; nextTime < untilTime; nextTime += timeFrequency)
            addLine('T', getNodes(lastEvent.iteration), nextTime, lastEvent.primalBound, lastEvent.globalDualBound);
    };

    for(size_t i = 0; i < events.size(); i++)
    {
        if(i == 0)
        {
            addLine('S', 0, events[i].time, events[i].primalBound, events[i].globalDualBound);
            continue;
        }

        addTimeLines(events[i].time, events[i - 1]);

        bool primalChanged = events[i].primalBound != events[i - 1].primalBound
            && !(isMissing(events[i].primalBound) && isMissing(events[i - 1].primalBound));

        if(primalChanged)
        {
            addLine(
                'I', getNodes(events[i].iteration), events[i].time, events[i].primalBound, events[i].globalDualBound);
        }
    }

    if(events.empty())
        addLine('S', 0, endTime, currentPrimalBound, globalDualBound);
    else
        addTimeLines(endTime, events.back());

    addLine('E', nodeCount, endTime, currentPrimalBound, globalDualBound);
    trace += "* solvetrace file closed\n";

    return (trace);
}

std::string Results::getSolutionPointText()
{
    std::string text = fmt::format("# The primal solution of {} by SHOT {}.{}.{}{}\n", env->problem->name,
        SHOT_VERSION_MAJOR, SHOT_VERSION_MINOR, SHOT_VERSION_PATCH, SHOT_VERSION_SUFFIX);

    if(primalSolution.size() != env->problem->allVariables.size())
        return (text + "# No primal solution was found\n");

    text += fmt::format("# Objective value: {}\n", getPrimalBound());
    text += fmt::format("# {}\n", terminationReasonDescription);

    for(auto& V : env->problem->allVariables)
    {
        // A name that would not be read back as one word is quoted, as std::quoted reads it
        bool isQuoted
            = V->name.empty() || V->name.front() == '#' || V->name.find_first_of(" \t\"\\") != std::string::npos;

        std::ostringstream name;

        if(isQuoted)
            name << std::quoted(V->name);
        else
            name << V->name;

        // The shortest representation that reads back as the same number
        text += fmt::format("{} {}\n", name.str(), primalSolution[V->getIndex()]);
    }

    return (text);
}

E_ModelReturnStatus Results::getModelReturnStatus()
{
    if(isRelativeObjectiveGapToleranceMet() || isAbsoluteObjectiveGapToleranceMet())
        return (E_ModelReturnStatus::OptimalGlobal);

    if(hasPrimalSolution())
        return (E_ModelReturnStatus::FeasibleSolution);

    if(terminationReason == E_TerminationReason::UnboundedProblem)
        return (hasPrimalSolution() ? E_ModelReturnStatus::Unbounded : E_ModelReturnStatus::UnboundedNoSolution);

    if(terminationReason == E_TerminationReason::InfeasibleProblem)
        return ((solutionIsGlobal || isInfeasibilityProven) ? E_ModelReturnStatus::InfeasibleGlobal
                                                            : E_ModelReturnStatus::InfeasibleLocal);

    if(terminationReason == E_TerminationReason::Error || terminationReason == E_TerminationReason::NumericIssues)
        return (hasPrimalSolution() ? E_ModelReturnStatus::FeasibleSolution : E_ModelReturnStatus::ErrorNoSolution);

    return (E_ModelReturnStatus::NoSolutionReturned);
}

std::string Results::getUserSpecifiedConvexityDescription()
{
    if(env->settings->getSetting<bool>("Model.Convexity.AssumeConvex"))
        return ("The whole problem has been assumed to be convex by the user (Model.Convexity.AssumeConvex)");

    if(!env->problem)
        return ("");

    // The parts of the problem that are convex only since their convexity has been specified
    std::vector<std::string> parts;

    if(env->problem->properties.isObjectiveConvexityUserSpecified)
        parts.push_back("the objective function");

    int numberOfConstraints = env->problem->properties.numberOfUserSpecifiedConvexConstraints;

    if(numberOfConstraints == 1)
        parts.push_back("one constraint");
    else if(numberOfConstraints > 1)
        parts.push_back(fmt::format("{} constraints", numberOfConstraints));

    if(parts.empty())
        return ("");

    return (fmt::format("The convexity of {} has been specified by the user instead of detected",
        (parts.size() == 2) ? parts[0] + " and " + parts[1] : parts[0]));
}

bool Results::hasPrimalSolution() { return (primalSolutions.size() > 0); }

void Results::savePrimalSolutionToFile(
    const PrimalSolution& solution, const VectorString& variables, const std::string& fileName)
{
    std::stringstream str;

    str << "Source: " << solution.sourceDescription;
    str << '\n';

    str << "Iteration found: " << solution.iterFound;
    str << '\n';

    str << "Objective value: " << Utilities::toStringFormat(solution.objValue, "{:.8f}", false);
    str << '\n';

    str << "Largest nonlinear error (in constraint " << solution.maxDeviatingConstraintNonlinear.index
        << "): " << Utilities::toStringFormat(solution.maxDeviatingConstraintNonlinear.value, "{:.8f}", false);
    str << '\n';

    str << "Largest linear error (in constraint " << solution.maxDeviatingConstraintLinear.index
        << "): " << Utilities::toStringFormat(solution.maxDeviatingConstraintLinear.value, "{:.8f}", false);
    str << '\n';

    str << "Projection to variable bounds performed: " << (solution.boundProjectionPerformed ? "true" : "false");
    str << '\n';

    str << "Integer rounding performed: " << (solution.integerRoundingPerformed ? "true" : "false");
    str << '\n';

    str << "Max integer rounding error: "
        << Utilities::toStringFormat(solution.maxIntegerToleranceError, "{:.8f}", false);

    str << '\n';
    str << '\n';

    str << "Solution point: ";
    str << '\n';

    str << std::setprecision(std::numeric_limits<double>::digits10);

    for(size_t i = 0; i < solution.point.size(); i++)
    {
        str << variables.at(i);
        str << "\t";
        str << solution.point.at(i);
        str << '\n';
    }

    Utilities::writeStringToFile(fileName, str.str());
}

void Results::savePrimalSolutionToFile(
    const PrimalSolution& solution, const Variables& variables, const std::string& fileName)
{
    std::stringstream str;

    str << "Source: " << solution.sourceDescription;
    str << '\n';

    str << "Iteration found: " << solution.iterFound;
    str << '\n';

    str << "Objective value: " << Utilities::toStringFormat(solution.objValue, "{:.8f}", false);
    str << '\n';

    str << "Largest nonlinear error (in constraint " << solution.maxDeviatingConstraintNonlinear.index
        << "): " << Utilities::toStringFormat(solution.maxDeviatingConstraintNonlinear.value, "{:.8f}", false);
    str << '\n';

    str << "Largest linear error (in constraint " << solution.maxDeviatingConstraintLinear.index
        << "): " << Utilities::toStringFormat(solution.maxDeviatingConstraintLinear.value, "{:.8f}", false);
    str << '\n';

    str << "Projection to variable bounds performed: " << (solution.boundProjectionPerformed ? "true" : "false");
    str << '\n';

    str << "Integer rounding performed: " << (solution.integerRoundingPerformed ? "true" : "false");
    str << '\n';

    str << "Max integer rounding error: "
        << Utilities::toStringFormat(solution.maxIntegerToleranceError, "{:.8f}", false);

    str << '\n';
    str << '\n';

    str << "Solution point: ";
    str << '\n';

    str << std::setprecision(std::numeric_limits<double>::digits10);

    for(size_t i = 0; i < solution.point.size(); i++)
    {
        if(i < variables.size())
            str << variables.at(i)->name;
        else
            str << '\t';
        str << '\t';
        str << solution.point.at(i);
        str << '\n';
    }

    Utilities::writeStringToFile(fileName, str.str());
}

void Results::increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType type)
{
    auto element = this->auxiliaryVariablesIntroduced.emplace(type, 1);

    if(!element.second)
    {
        // Element already exists
        element.first->second += 1;
    }
}

int Results::getAuxiliaryVariableCounter(E_AuxiliaryVariableType type)
{
    if(this->auxiliaryVariablesIntroduced[type] == 0)
        return 0;
    else
        return (this->auxiliaryVariablesIntroduced[type]);
}

} // namespace SHOT
