/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskReformulateProblem.h"

#include "../DualSolver.h"
#include "../MIPSolver/IMIPSolver.h"
#include "../MIPSolver/MIPSolverBase.h"
#include "../MIPSolver/MIPSolverCapabilities.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Utilities.h"
#include "../Timing.h"

#include "../Model/QuadraticTermsMatrixData.h"
#include "../Model/ScopedArtificialBoundRelaxation.h"
#include "../Model/Simplifications.h"

#include "../Presolve/PresolveStrategy.h"

#include <algorithm>
#include <cstdio>

namespace SHOT
{

// A key identifying an expression by its structure, i.e., its operations, the indexes of its variables and the exact
// values of its constants. The children of sums and products are sorted, since their order does not matter.
static std::string getStructuralKey(const NonlinearExpression* expression)
{
    std::string key = std::to_string(static_cast<int>(expression->getType()));

    // The hexadecimal format is exact, unlike the default output format with six significant digits
    auto getExactValue = [](double value)
    {
        char text[32];
        std::snprintf(text, sizeof(text), "%a", value);
        return (std::string(text));
    };

    if(expression->getType() == E_NonlinearExpressionTypes::Constant)
        return (key + ":" + getExactValue(static_cast<const ExpressionConstant*>(expression)->constant));

    // The exponent is not a child of the expression
    if(expression->getType() == E_NonlinearExpressionTypes::SignPower)
        key += ":" + getExactValue(static_cast<const ExpressionSignPower*>(expression)->exponent);

    if(expression->getType() == E_NonlinearExpressionTypes::Variable)
        return (key + ":" + std::to_string(static_cast<const ExpressionVariable*>(expression)->variable->getIndex()));

    std::vector<std::string> childKeys;

    if(auto unary = dynamic_cast<const ExpressionUnary*>(expression))
    {
        childKeys.push_back(getStructuralKey(unary->child.get()));
    }
    else if(auto binary = dynamic_cast<const ExpressionBinary*>(expression))
    {
        childKeys.push_back(getStructuralKey(binary->firstChild.get()));
        childKeys.push_back(getStructuralKey(binary->secondChild.get()));
    }
    else if(auto general = dynamic_cast<const ExpressionGeneral*>(expression))
    {
        for(auto& C : general->children)
            childKeys.push_back(getStructuralKey(C.get()));

        if(expression->getType() == E_NonlinearExpressionTypes::Sum
            || expression->getType() == E_NonlinearExpressionTypes::Product)
            std::sort(childKeys.begin(), childKeys.end());
    }

    key += "(";

    for(size_t i = 0; i < childKeys.size(); i++)
        key += (i == 0 ? "" : ",") + childKeys[i];

    return (key + ")");
}

// A polynomial of at most degree two, by the indexes of its variables, with the quadratic terms keyed by the ordered
// pair of indexes
struct PolynomialParts
{
    double constant = 0.0;
    std::map<int, double> linear;
    std::map<std::pair<int, int>, double> quadratic;

    int degree() const { return (!quadratic.empty() ? 2 : (!linear.empty() ? 1 : 0)); }

    void scale(double factor)
    {
        constant *= factor;

        for(auto& [index, coefficient] : linear)
            coefficient *= factor;

        for(auto& [indexes, coefficient] : quadratic)
            coefficient *= factor;
    }

    void add(const PolynomialParts& other)
    {
        constant += other.constant;

        for(auto& [index, coefficient] : other.linear)
            linear[index] += coefficient;

        for(auto& [indexes, coefficient] : other.quadratic)
            quadratic[indexes] += coefficient;
    }

    void removeZeros()
    {
        for(auto it = linear.begin(); it != linear.end();)
            it = (it->second == 0.0) ? linear.erase(it) : std::next(it);

        for(auto it = quadratic.begin(); it != quadratic.end();)
            it = (it->second == 0.0) ? quadratic.erase(it) : std::next(it);
    }
};

static std::optional<PolynomialParts> multiplyPolynomials(const PolynomialParts& first, const PolynomialParts& second)
{
    if(first.degree() + second.degree() > 2)
        return (std::nullopt);

    PolynomialParts result;
    result.constant = first.constant * second.constant;

    for(auto& [index, coefficient] : first.linear)
        result.linear[index] += coefficient * second.constant;

    for(auto& [index, coefficient] : second.linear)
        result.linear[index] += coefficient * first.constant;

    for(auto& [indexes, coefficient] : first.quadratic)
        result.quadratic[indexes] += coefficient * second.constant;

    for(auto& [indexes, coefficient] : second.quadratic)
        result.quadratic[indexes] += coefficient * first.constant;

    for(auto& [firstIndex, firstCoefficient] : first.linear)
    {
        for(auto& [secondIndex, secondCoefficient] : second.linear)
        {
            auto indexes = std::minmax(firstIndex, secondIndex);
            result.quadratic[{ indexes.first, indexes.second }] += firstCoefficient * secondCoefficient;
        }
    }

    return (result);
}

// The expression as a polynomial of at most degree two, if it is one
static std::optional<PolynomialParts> getPolynomialParts(const NonlinearExpression* expression)
{
    switch(expression->getType())
    {
    case E_NonlinearExpressionTypes::Constant:
    {
        PolynomialParts parts;
        parts.constant = static_cast<const ExpressionConstant*>(expression)->constant;
        return (parts);
    }
    case E_NonlinearExpressionTypes::Variable:
    {
        PolynomialParts parts;
        parts.linear[static_cast<const ExpressionVariable*>(expression)->variable->getIndex()] = 1.0;
        return (parts);
    }
    case E_NonlinearExpressionTypes::Negate:
    {
        auto parts = getPolynomialParts(static_cast<const ExpressionNegate*>(expression)->child.get());

        if(parts)
            parts->scale(-1.0);

        return (parts);
    }
    case E_NonlinearExpressionTypes::Square:
    {
        auto parts = getPolynomialParts(static_cast<const ExpressionSquare*>(expression)->child.get());

        if(!parts)
            return (std::nullopt);

        return (multiplyPolynomials(parts.value(), parts.value()));
    }
    case E_NonlinearExpressionTypes::Power:
    {
        auto power = static_cast<const ExpressionPower*>(expression);

        if(power->secondChild->getType() != E_NonlinearExpressionTypes::Constant)
            return (std::nullopt);

        double exponent = static_cast<const ExpressionConstant*>(power->secondChild.get())->constant;
        auto parts = getPolynomialParts(power->firstChild.get());

        if(!parts)
            return (std::nullopt);

        if(exponent == 0.0)
        {
            PolynomialParts one;
            one.constant = 1.0;
            return (one);
        }
        else if(exponent == 1.0)
        {
            return (parts);
        }
        else if(exponent == 2.0)
        {
            return (multiplyPolynomials(parts.value(), parts.value()));
        }

        return (std::nullopt);
    }
    case E_NonlinearExpressionTypes::Divide:
    {
        auto division = static_cast<const ExpressionDivide*>(expression);

        if(division->secondChild->getType() != E_NonlinearExpressionTypes::Constant)
            return (std::nullopt);

        double divisor = static_cast<const ExpressionConstant*>(division->secondChild.get())->constant;

        if(divisor == 0.0)
            return (std::nullopt);

        auto parts = getPolynomialParts(division->firstChild.get());

        if(parts)
            parts->scale(1.0 / divisor);

        return (parts);
    }
    case E_NonlinearExpressionTypes::Sum:
    {
        PolynomialParts result;

        for(auto& C : static_cast<const ExpressionSum*>(expression)->children)
        {
            auto parts = getPolynomialParts(C.get());

            if(!parts)
                return (std::nullopt);

            result.add(parts.value());
        }

        return (result);
    }
    case E_NonlinearExpressionTypes::Product:
    {
        PolynomialParts result;
        result.constant = 1.0;

        for(auto& C : static_cast<const ExpressionProduct*>(expression)->children)
        {
            auto parts = getPolynomialParts(C.get());

            if(!parts)
                return (std::nullopt);

            auto product = multiplyPolynomials(result, parts.value());

            if(!product)
                return (std::nullopt);

            result = std::move(product.value());
        }

        return (result);
    }
    default:
        return (std::nullopt);
    }
}

// The degree of the expression as a polynomial of at most degree two, from its structure and without expanding it, if
// it is one. Terms that cancel each other are not detected, so the degree can be higher than that of its expansion.
static std::optional<int> getPolynomialDegree(const NonlinearExpression* expression)
{
    switch(expression->getType())
    {
    case E_NonlinearExpressionTypes::Constant:
        return (0);
    case E_NonlinearExpressionTypes::Variable:
        return (1);
    case E_NonlinearExpressionTypes::Negate:
        return (getPolynomialDegree(static_cast<const ExpressionNegate*>(expression)->child.get()));
    case E_NonlinearExpressionTypes::Square:
    {
        auto degree = getPolynomialDegree(static_cast<const ExpressionSquare*>(expression)->child.get());

        if(!degree || 2 * degree.value() > 2)
            return (std::nullopt);

        return (2 * degree.value());
    }
    case E_NonlinearExpressionTypes::Power:
    {
        auto power = static_cast<const ExpressionPower*>(expression);

        if(power->secondChild->getType() != E_NonlinearExpressionTypes::Constant)
            return (std::nullopt);

        double exponent = static_cast<const ExpressionConstant*>(power->secondChild.get())->constant;
        auto degree = getPolynomialDegree(power->firstChild.get());

        if(!degree)
            return (std::nullopt);

        if(exponent == 0.0)
            return (0);
        else if(exponent == 1.0)
            return (degree);
        else if(exponent == 2.0 && 2 * degree.value() <= 2)
            return (2 * degree.value());

        return (std::nullopt);
    }
    case E_NonlinearExpressionTypes::Divide:
    {
        auto division = static_cast<const ExpressionDivide*>(expression);

        if(division->secondChild->getType() != E_NonlinearExpressionTypes::Constant
            || static_cast<const ExpressionConstant*>(division->secondChild.get())->constant == 0.0)
            return (std::nullopt);

        return (getPolynomialDegree(division->firstChild.get()));
    }
    case E_NonlinearExpressionTypes::Sum:
    {
        int result = 0;

        for(auto& C : static_cast<const ExpressionSum*>(expression)->children)
        {
            auto degree = getPolynomialDegree(C.get());

            if(!degree)
                return (std::nullopt);

            result = std::max(result, degree.value());
        }

        return (result);
    }
    case E_NonlinearExpressionTypes::Product:
    {
        int result = 0;

        for(auto& C : static_cast<const ExpressionProduct*>(expression)->children)
        {
            auto degree = getPolynomialDegree(C.get());

            if(!degree)
                return (std::nullopt);

            result += degree.value();

            if(result > 2)
                return (std::nullopt);
        }

        return (result);
    }
    default:
        return (std::nullopt);
    }
}

// A key identifying a polynomial by the exact values of its coefficients and the indexes of its variables
static std::string getPolynomialKey(const PolynomialParts& parts)
{
    // The hexadecimal format is exact, unlike the default output format with six significant digits
    auto format = [](double value)
    {
        char text[32];
        std::snprintf(text, sizeof(text), "%a", value);
        return (std::string(text));
    };

    std::string key = format(parts.constant);

    for(auto& [index, coefficient] : parts.linear)
        key += ";" + std::to_string(index) + ":" + format(coefficient);

    for(auto& [indexes, coefficient] : parts.quadratic)
        key += ";" + std::to_string(indexes.first) + "*" + std::to_string(indexes.second) + ":" + format(coefficient);

    return (key);
}

// The objective function is minimized in the reformulated problem, so a maximized one has its terms negated
static SignomialTermPtr copySignomialTerm(const SignomialTermPtr& term, bool reversedSign, ProblemPtr destination)
{
    auto copiedTerm = std::make_shared<SignomialTerm>(term.get(), destination);

    if(reversedSign)
        copiedTerm->coefficient *= -1.0;

    return (copiedTerm);
}

// The bounds of an auxiliary variable from those of the function that defines it. Interval arithmetic with infinite
// values can give, e.g., inf - inf, which is not a number and gives no information about either bound.
static Interval getAuxiliaryVariableBounds(const Interval& functionBounds)
{
    if(std::isnan(functionBounds.l()) || std::isnan(functionBounds.u()))
        return (Interval(SHOT_DBL_MIN, SHOT_DBL_MAX));

    return (Interval(std::max(functionBounds.l(), SHOT_DBL_MIN), std::min(functionBounds.u(), SHOT_DBL_MAX)));
}

TaskReformulateProblem::TaskReformulateProblem(EnvironmentPtr envPtr, VectorDouble startingPoint)
    : TaskBase(envPtr), sourceProblem(env->presolvedProblem)
{
    ScopedTimer reformulationTimer(env->timing, "ProblemReformulation");

    auto quadraticStrategy = static_cast<ES_QuadraticProblemStrategy>(
        env->settings->getSetting<int>("Model.Reformulation.Quadratics.Strategy"));

    auto integerBilinearStrategy = static_cast<ES_ReformulateBilinearInteger>(
        env->settings->getSetting<int>("Model.Reformulation.Bilinear.IntegerFormulation"));

    auto solver = static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver"));
    auto capabilities = getMIPSolverCapabilities(solver);

    if(!capabilities)
        throw Exception(" Cannot reformulate a problem for an unavailable MIP solver.");

    bool retainObjective = quadraticStrategy != ES_QuadraticProblemStrategy::Nonlinear;
    bool retainConstraints = quadraticStrategy >= ES_QuadraticProblemStrategy::ConvexQuadraticallyConstrained;
    bool retainNonconvex = quadraticStrategy == ES_QuadraticProblemStrategy::NonconvexQuadraticallyConstrained;
    useConvexQuadraticObjective = retainObjective && capabilities->convexQuadraticObjective;
    useNonconvexQuadraticObjective = retainObjective && capabilities->nonconvexQuadraticObjective;
    useConvexQuadraticConstraints = retainConstraints && capabilities->convexQuadraticConstraints;
    useNonconvexQuadraticConstraints = retainNonconvex && capabilities->nonconvexQuadraticConstraints;
    useSecondOrderConeReformulation
        = env->settings->getSetting<bool>("Model.Reformulation.Quadratics.SecondOrderCones");

    // Gurobi's PSDTol is configured from SHOT's eigenvalue tolerance. This numerical acceptance rule is separate
    // from support for genuinely nonconvex quadratic constraints.
    useConvexQuadraticConstraintsWithinTolerance = useConvexQuadraticConstraints && solver == ES_MIPSolver::Gurobi;

    useIntegerBilinearTermReformulation = integerBilinearStrategy == ES_ReformulateBilinearInteger::Yes
        || (integerBilinearStrategy == ES_ReformulateBilinearInteger::NoIfQuadraticSupport
            && !useNonconvexQuadraticConstraints);

    // Some backends solve nonconvex quadratic objectives globally only with linear constraints. Keep the exact
    // objective and handle the convex constraints with cuts instead, unless the objective is made an epigraph.
    const auto& objective = sourceProblem->objectiveFunction->properties;

    if(capabilities->nonconvexObjectiveExcludesQuadraticConstraints
        && (useConvexQuadraticObjective || useNonconvexQuadraticObjective)
        && objective.classification == E_ObjectiveFunctionClassification::Quadratic
        && objective.convexity != (objective.isMinimize ? E_Convexity::Convex : E_Convexity::Concave)
        && objective.convexity != E_Convexity::Linear
        && static_cast<ES_ObjectiveEpigraphStrategy>(
               env->settings->getSetting<int>("Model.Reformulation.ObjectiveFunction.EpigraphStrategy"))
            != ES_ObjectiveEpigraphStrategy::EpigraphConstraint)
    {
        useConvexQuadraticConstraints = false;
        useConvexQuadraticConstraintsWithinTolerance = false;
    }

    extractQuadraticTermsFromNonconvexExpressions
        = (env->settings->getSetting<int>("Model.Reformulation.Quadratics.ExtractStrategy")
            == static_cast<int>(ES_QuadraticTermsExtractStrategy::ExtractToEqualityConstraintIfNonconvex));

    extractQuadraticTermsFromConvexExpressions
        = (env->settings->getSetting<int>("Model.Reformulation.Quadratics.ExtractStrategy")
            == static_cast<int>(ES_QuadraticTermsExtractStrategy::ExtractToEqualityConstraintAlways));

    maxBilinearIntegerReformulationDomain
        = env->settings->getSetting<int>("Model.Reformulation.Bilinear.IntegerFormulation.MaxDomain");

    complementarityFormulation = static_cast<ES_ComplementarityFormulation>(
        env->settings->getSetting<int>("Model.Reformulation.Complementarity.Formulation"));
    maximumComplementarityBigM = env->settings->getSetting<double>("Model.Reformulation.Complementarity.MaximumBigM");
    useComplementaritySOS1 = capabilities->SOS1
        && (complementarityFormulation == ES_ComplementarityFormulation::SOS1
            || complementarityFormulation == ES_ComplementarityFormulation::Automatic);

    argumentExtraction = static_cast<ES_NonlinearArgumentExtraction>(
        env->settings->getSetting<int>("Model.Reformulation.NonlinearExpressions.ExtractLinearArguments"));

    // The equality constraint of a quadratic argument is nonconvex
    extractQuadraticArguments
        = env->settings->getSetting<bool>("Model.Reformulation.NonlinearExpressions.ExtractQuadraticArguments")
        && useNonconvexQuadraticConstraints;

    auxVariableCounter = sourceProblem->properties.numberOfVariables;
    auxConstraintCounter = sourceProblem->properties.numberOfNumericConstraints;

    reformulatedProblem = std::make_shared<Problem>(env);
    reformulatedProblem->name = sourceProblem->name + " (reformulated)";
    reformulatedProblem->properties.isReformulated = true;

    reformulatedProblem->variableLowerBounds = sourceProblem->variableLowerBounds;
    reformulatedProblem->variableUpperBounds = sourceProblem->variableUpperBounds;

    // Copying variables
    for(auto& V : sourceProblem->allVariables)
    {
        auto variable
            = std::make_shared<Variable>(V->name, V->properties.type, V->lowerBound, V->upperBound, V->semiBound);

        variable->properties.hasLowerBoundBeenTightened = V->properties.hasLowerBoundBeenTightened;
        variable->properties.hasUpperBoundBeenTightened = V->properties.hasUpperBoundBeenTightened;

        reformulatedProblem->add(std::move(variable));
    }

    // The bounds of the auxiliary variables, the big-M values and the convexity of the terms must also hold when the
    // artificial bounds have been removed. The bounds of the reformulated problem are compared with those of the source
    // problem to find the artificial ones, so they are relaxed first.
    ScopedArtificialBoundRelaxation reformulatedBoundRelaxation(reformulatedProblem);
    ScopedArtificialBoundRelaxation sourceBoundRelaxation(sourceProblem);

    // With few products of binaries, the formulation Simple gives the MIP solvers better dual bounds, and factoring
    // pays off only for many products
    if(env->settings->getSetting<bool>("Model.Reformulation.Monomials.Factor")
        && env->settings->getSetting<int>("Model.Reformulation.Monomials.Formulation")
            == static_cast<int>(ES_ReformulationBinaryMonomials::Simple))
    {
        std::set<std::vector<int>> binaryProducts;

        auto addBinaryProducts = [&binaryProducts](const MonomialTerms& terms)
        {
            for(auto& T : terms)
            {
                if(!T->isBinary)
                    continue;

                std::vector<int> indexes;
                indexes.reserve(T->variables.size());

                for(auto& V : T->variables)
                    indexes.push_back(V->getIndex());

                std::sort(indexes.begin(), indexes.end());
                indexes.erase(std::unique(indexes.begin(), indexes.end()), indexes.end());

                if(indexes.size() > 1)
                    binaryProducts.insert(std::move(indexes));
            }
        };

        if(sourceProblem->objectiveFunction->properties.hasMonomialTerms)
        {
            addBinaryProducts(
                std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction)->monomialTerms);
        }

        for(auto& C : sourceProblem->numericConstraints)
        {
            if(C->properties.hasMonomialTerms)
                addBinaryProducts(std::dynamic_pointer_cast<NonlinearConstraint>(C)->monomialTerms);
        }

        auto minimumProducts = env->settings->getSetting<int>("Model.Reformulation.Monomials.FactorMinimumProducts");
        factorBinaryProducts = binaryProducts.size() > 0 && binaryProducts.size() >= (size_t)minimumProducts;

        if(binaryProducts.size() > 0)
        {
            env->output->outputDebug(fmt::format(" {} distinct products of binaries; they are {}factored.",
                binaryProducts.size(), factorBinaryProducts ? "" : "not "));
        }
    }

    env->output->outputPhase("Reformulate constraints");
    reformulateConstraints();

    // Copying special ordered sets; a MIP solver without support for those of type 1 gets binaries instead
    for(size_t i = 0; i < sourceProblem->specialOrderedSets.size(); i++)
    {
        auto& S = sourceProblem->specialOrderedSets[i];

        if(S->type == E_SOSType::One && !capabilities->SOS1 && reformulateSpecialOrderedSet1(S, static_cast<int>(i)))
            continue;

        auto SOS = std::make_shared<SpecialOrderedSet>();
        SOS->type = S->type;
        SOS->weights = S->weights;

        for(auto& VAR : S->variables)
            SOS->variables.push_back(reformulatedProblem->getVariable(VAR->getIndex()));

        reformulatedProblem->add(std::move(SOS));
    }

    env->output->outputPhase("Reformulate objective");
    reformulateObjectiveFunction();

    env->output->outputPhase("Reformulate sums of squares");
    createSquareReformulations();

    env->output->outputPhase("Reformulate bilinear terms");
    createBilinearReformulations();

    reportBilinearReformulations();

    if(numberOfNonReformulatedComplementarityConstraints > 0)
    {
        env->output->outputInfo(fmt::format(" {} complementarity constraints not reformulated: a variable bound is "
                                            "missing or over Complementarity.MaximumBigM = {}, and SOS1 constraints "
                                            "are not used.",
            numberOfNonReformulatedComplementarityConstraints, maximumComplementarityBigM));
    }

    reformulatedProblem->properties.numberOfAddedLinearizations = sourceProblem->properties.numberOfAddedLinearizations;

    // The lower sides of the auxiliary equality constraints are the last constraints of the problem
    for(auto& C : deferredConstraints)
        reformulatedProblem->add(C);

    deferredConstraints.clear();

    // All constraints and the objective are known now, so it can be decided which absolute values need an upper bound
    addUpperBoundsOfAbsoluteValues();

    sourceBoundRelaxation.restore();
    reformulatedBoundRelaxation.restore();

    reformulatedProblem->finalize();

#ifndef NDEBUG
    // All nonlinear constraints must now be of the form f(x) <= U, which is assumed when hyperplanes are generated
    for(auto& C : reformulatedProblem->nonlinearConstraints)
        assert(C->valueLHS == SHOT_DBL_MIN);
#endif

    // CPLEX cannot solve a dual problem with both a nonconvex quadratic objective function and quadratic constraints,
    // which the choice of the constraints above avoids in general. Should both remain, the objective function is
    // regarded as nonlinear.
    bool isQuadraticObjectiveUnsupported = false;

    if(env->settings->getSetting<int>("Dual.MIP.Solver") == (int)ES_MIPSolver::Cplex
        && reformulatedProblem->quadraticConstraints.size() > 0)
    {
        if(auto quadraticObjective
            = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(reformulatedProblem->objectiveFunction);
            quadraticObjective
            && quadraticObjective->quadraticTerms.getConvexity()
                != (quadraticObjective->properties.isMinimize ? E_Convexity::Convex : E_Convexity::Concave)
            && quadraticObjective->quadraticTerms.getConvexity() != E_Convexity::Linear)
            isQuadraticObjectiveUnsupported = true;
    }

    // Fixing that a quadratic objective changed into a nonlinear objective is correctly identified
    if((!(useConvexQuadraticObjective || useNonconvexQuadraticObjective) || isQuadraticObjectiveUnsupported)
        && reformulatedProblem->objectiveFunction->properties.classification
            == E_ObjectiveFunctionClassification::Quadratic)
    {
        reformulatedProblem->objectiveFunction->properties.classification
            = E_ObjectiveFunctionClassification::QuadraticConsideredAsNonlinear;
        reformulatedProblem->properties.isMIQPProblem = false;
        reformulatedProblem->properties.isMINLPProblem = true;
    }

    env->reformulatedProblem = reformulatedProblem;

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        std::stringstream filename;
        filename << env->settings->getSetting<std::string>("Output.Debug.Path");
        filename << "/reformulatedproblem";
        filename << ".txt";

        std::stringstream problem;
        problem << env->reformulatedProblem;

        Utilities::writeStringToFile(filename.str(), problem.str());
    }

    // The starting point of the original problem gives the objective cutoff of optimality-based bound tightening
    PresolveStrategy(env, reformulatedProblem, std::move(startingPoint)).run();
}

TaskReformulateProblem::~TaskReformulateProblem() = default;

void TaskReformulateProblem::run() { }

std::string TaskReformulateProblem::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

void TaskReformulateProblem::reformulateObjectiveFunction()
{
    auto epigraphStrategy = static_cast<ES_ObjectiveEpigraphStrategy>(
        env->settings->getSetting<int>("Model.Reformulation.ObjectiveFunction.EpigraphStrategy"));

    if(sourceProblem->objectiveFunction->properties.classification == E_ObjectiveFunctionClassification::Linear)
    {
        // Linear objective function
        auto sourceObjective = std::dynamic_pointer_cast<LinearObjectiveFunction>(sourceProblem->objectiveFunction);

        auto destinationObjective = std::make_shared<LinearObjectiveFunction>();
        destinationObjective->ownerProblem = reformulatedProblem;

        copyLinearTermsToObjectiveFunction(sourceObjective->linearTerms, destinationObjective);

        destinationObjective->direction = sourceProblem->objectiveFunction->direction;

        // The constant already contains the terms of the fixed variables, which were added when copying the terms
        destinationObjective->constant += sourceProblem->objectiveFunction->constant;

        reformulatedProblem->add(std::move(destinationObjective));

        return;
    }

    if(sourceProblem->objectiveFunction->properties.classification >= E_ObjectiveFunctionClassification::Quadratic
        && epigraphStrategy == ES_ObjectiveEpigraphStrategy::EpigraphConstraint)
    {
        // Rewrite objective as objective constraint, aka epigraph
        createEpigraphConstraint();
        return;
    }

    bool isFunctionConvexityUserSpecified
        = sourceProblem->objectiveFunction->properties.userFunctionConvexity != E_Convexity::NotSet;

    // The eigenvalues are not calculated when the convexity is specified by the user, but a MIP solver that only
    // supports convex quadratic objective functions must not be given another one
    bool isQuadraticObjectiveSupported = true;

    if(isFunctionConvexityUserSpecified
        && sourceProblem->objectiveFunction->properties.classification == E_ObjectiveFunctionClassification::Quadratic
        && !useNonconvexQuadraticObjective)
    {
        auto convexity = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(sourceProblem->objectiveFunction)
                             ->quadraticTerms.getConvexity();

        isQuadraticObjectiveSupported = convexity
            == (sourceProblem->objectiveFunction->properties.isMinimize ? E_Convexity::Convex : E_Convexity::Concave);
    }

    const auto& objectiveProperties = sourceProblem->objectiveFunction->properties;
    bool isObjectiveConvex = objectiveProperties.convexity == E_Convexity::Linear
        || objectiveProperties.convexity
            == (objectiveProperties.isMinimize ? E_Convexity::Convex : E_Convexity::Concave);

    if(((isObjectiveConvex && useConvexQuadraticObjective) || useNonconvexQuadraticObjective)
        && sourceProblem->objectiveFunction->properties.classification == E_ObjectiveFunctionClassification::Quadratic
        && isQuadraticObjectiveSupported
        && !requiresIntegerBilinearReformulation(
            std::dynamic_pointer_cast<QuadraticObjectiveFunction>(sourceProblem->objectiveFunction)->quadraticTerms))
    {
        // Quadratic objective function
        auto destinationObjective = std::make_shared<QuadraticObjectiveFunction>();
        destinationObjective->ownerProblem = reformulatedProblem;
        auto sourceObjective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(sourceProblem->objectiveFunction);

        copyLinearTermsToObjectiveFunction(sourceObjective->linearTerms, destinationObjective);

        // A convex quadratic objective function, or a concave one that is maximized, is given to the MIP solver as a
        // weighted sum of squares of linear functions from its decomposition. Its matrix may otherwise be
        // rank-deficient with a wide range of coefficients, e.g., for a sum of squares of linear functions that a
        // modeling system has expanded, and round-off then makes it slightly indefinite, so that the MIP solver fails
        // with numerical issues.
        auto quadraticDecompositionMethod = static_cast<ES_QuadraticDecomposition>(
            env->settings->getSetting<int>("Model.Reformulation.Quadratics.Decomposition.Method"));

        std::optional<LinearTerms> decomposedTerms;
        auto squareTerms = std::make_shared<QuadraticTerms>();

        if(env->settings->getSetting<bool>("Model.Reformulation.Quadratics.Decomposition.Objective")
            && quadraticDecompositionMethod != ES_QuadraticDecomposition::None
            && objectiveProperties.convexity != E_Convexity::Linear && isObjectiveConvex
            && !isFunctionConvexityUserSpecified && !sourceObjective->quadraticTerms.allSquares)
        {
            // A well-conditioned matrix gives the MIP solver no numerical issues, and its decomposition has as many
            // components as variables, often with dense linear functions, which makes the MIP problem larger and
            // slower to solve. The condition is estimated by the ratio of the smallest and the largest pivot of the
            // LDL factorization, which fails for many singular matrices.
            QuadraticTerms negatedTerms;

            if(objectiveProperties.isMaximize)
                negatedTerms = createNegatedQuadraticTerms(sourceObjective->quadraticTerms);

            auto& quadraticTerms = objectiveProperties.isMaximize ? negatedTerms : sourceObjective->quadraticTerms;

            quadraticTerms.performLDLFactorization(
                env->settings->getSetting<double>("Model.Reformulation.Quadratics.Decomposition.LDLMaximumFill"));

            bool isIllConditioned = !quadraticTerms.LDLFactorizationSuccessful;

            if(quadraticTerms.LDLFactorizationSuccessful && quadraticTerms.LDLDiag.size() > 0)
            {
                auto pivotRatio = env->settings->getSetting<double>(
                    "Model.Reformulation.Quadratics.Decomposition.ObjectivePivotRatio");
                double smallestPivot = SHOT_DBL_MAX;
                double largestPivot = 0.0;

                for(auto pivot : quadraticTerms.LDLDiag)
                {
                    smallestPivot = std::min(smallestPivot, std::abs(pivot));
                    largestPivot = std::max(largestPivot, std::abs(pivot));
                }

                isIllConditioned = smallestPivot < pivotRatio * largestPivot;
            }

            if(isIllConditioned)
            {
                if(quadraticDecompositionMethod == ES_QuadraticDecomposition::EigenValueDecomposition)
                    decomposedTerms = doEigenvalueDecomposition(quadraticTerms, squareTerms);
                else
                    decomposedTerms = doLDLDecomposition(quadraticTerms, squareTerms);
            }

            // The function that was decomposed had its signs reversed
            if(decomposedTerms && objectiveProperties.isMaximize)
            {
                for(auto& T : *decomposedTerms)
                    T->coefficient *= -1.0;

                for(auto& T : *squareTerms)
                    T->coefficient *= -1.0;
            }
        }

        if(decomposedTerms)
        {
            destinationObjective->add(*decomposedTerms);
            destinationObjective->add(*squareTerms);
        }
        else
        {
            copyQuadraticTermsToObjectiveFunction(sourceObjective->quadraticTerms, destinationObjective);
        }

        destinationObjective->direction = sourceProblem->objectiveFunction->direction;

        // The constant already contains the terms of the fixed variables, which were added when copying the terms
        destinationObjective->constant += sourceProblem->objectiveFunction->constant;

        destinationObjective->setFunctionConvexity(sourceProblem->objectiveFunction->properties.userFunctionConvexity);

        reformulatedProblem->add(std::move(destinationObjective));

        return;
    }

    if(isFunctionConvexityUserSpecified)
    {
        copyObjectiveFunctionWithUserSpecifiedConvexity();
        return;
    }

    // Objective is to be regarded as nonlinear

    bool copyOriginalLinearTerms = false;

    // These will be added to the new constraint, and their signs have been altered
    LinearTerms destinationLinearTerms;
    destinationLinearTerms.takeOwnership(reformulatedProblem);
    QuadraticTerms destinationQuadraticTerms;
    destinationQuadraticTerms.takeOwnership(reformulatedProblem);
    MonomialTerms destinationMonomialTerms;
    destinationMonomialTerms.takeOwnership(reformulatedProblem);
    SignomialTerms destinationSignomialTerms;
    destinationSignomialTerms.takeOwnership(reformulatedProblem);

    bool isSignReversed = sourceProblem->objectiveFunction->properties.isMaximize;

    // The constant from quadratic terms with fixed variables, with its sign already reversed if needed
    double quadraticConstant = 0.0;

    if(sourceProblem->objectiveFunction->properties.hasLinearTerms)
        copyOriginalLinearTerms = true;

    if(sourceProblem->objectiveFunction->properties.hasQuadraticTerms)
    {
        auto sourceObjective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(sourceProblem->objectiveFunction);

        auto [tmpLinearTerms, tmpQuadraticTerms, tmpConstant]
            = reformulateAndPartitionQuadraticSum(sourceObjective->quadraticTerms, isSignReversed,
                static_cast<ES_PartitionNonlinearSums>(
                    env->settings->getSetting<int>("Model.Reformulation.ObjectiveFunction.PartitionQuadraticTerms")),
                true);

        destinationLinearTerms.add(tmpLinearTerms);
        destinationQuadraticTerms.add(tmpQuadraticTerms);
        quadraticConstant = tmpConstant;
    }

    if(sourceProblem->objectiveFunction->properties.hasMonomialTerms)
    {
        auto sourceObjective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction);

        // The binary monomials are reformulated as in the constraints, and the remaining ones partitioned or kept
        MonomialTerms remainingMonomialTerms;

        if(env->settings->getSetting<int>("Model.Reformulation.Monomials.Formulation")
            != static_cast<int>(ES_ReformulationBinaryMonomials::None))
        {
            auto [tmpLinearTerms, tmpMonomialTerms]
                = reformulateMonomialSum(sourceObjective->monomialTerms, isSignReversed);

            destinationLinearTerms.add(tmpLinearTerms);
            remainingMonomialTerms = tmpMonomialTerms;
        }
        else
        {
            remainingMonomialTerms = sourceObjective->monomialTerms;
        }

        if(static_cast<ES_PartitionNonlinearSums>(
               env->settings->getSetting<int>("Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms"))
                == ES_PartitionNonlinearSums::Always
            && remainingMonomialTerms.size() > 1)
        {
            auto tmpLinearTerms = partitionMonomialTerms(remainingMonomialTerms, isSignReversed);
            destinationLinearTerms.add(tmpLinearTerms);
        }
        else // Monomials are always nonconvex
        {
            for(auto& T : remainingMonomialTerms)
            {
                auto monomialTerm = std::make_shared<MonomialTerm>(T.get(), reformulatedProblem);

                if(isSignReversed)
                    monomialTerm->coefficient *= -1.0;

                destinationMonomialTerms.add(monomialTerm);
            }
        }
    }

    if(sourceProblem->objectiveFunction->properties.hasSignomialTerms)
    {
        auto sourceObjective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction);

        if(static_cast<ES_PartitionNonlinearSums>(
               env->settings->getSetting<int>("Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms"))
            == ES_PartitionNonlinearSums::Always)
        {
            auto tmpLinearTerms = partitionSignomialTerms(sourceObjective->signomialTerms, isSignReversed);
            destinationLinearTerms.add(tmpLinearTerms);
        }
        else if(static_cast<ES_PartitionNonlinearSums>(
                    env->settings->getSetting<int>("Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms"))
            == ES_PartitionNonlinearSums::IfConvex)
        {
            bool areAllConvex = false;

            if(!isSignReversed && sourceObjective->signomialTerms.checkAllForConvexityType(E_Convexity::Convex))
                areAllConvex = true;
            else if(isSignReversed && sourceObjective->signomialTerms.checkAllForConvexityType(E_Convexity::Concave))
                areAllConvex = true;

            if(areAllConvex)
            {
                auto tmpLinearTerms = partitionSignomialTerms(sourceObjective->signomialTerms, isSignReversed);
                destinationLinearTerms.add(tmpLinearTerms);
            }
            else
            {
                for(auto& T : sourceObjective->signomialTerms)
                    destinationSignomialTerms.add(copySignomialTerm(T, isSignReversed, reformulatedProblem));
            }
        }
        else
        {
            for(auto& T : sourceObjective->signomialTerms)
                destinationSignomialTerms.add(copySignomialTerm(T, isSignReversed, reformulatedProblem));
        }
    }

    // The nonlinear expression is reformulated, and the linear and quadratic terms it simplifies to, e.g., from
    // extracted arguments, are moved out of it, before the rest is partitioned or kept in the objective function
    NonlinearExpressionPtr destinationNonlinearExpression;

    if(sourceProblem->objectiveFunction->properties.hasNonlinearExpression)
    {
        auto sourceObjective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction);

        auto objectivePartitionQuadraticTermsStrategy = static_cast<ES_PartitionNonlinearSums>(
            env->settings->getSetting<int>("Model.Reformulation.ObjectiveFunction.PartitionQuadraticTerms"));

        // The bounds of the reformulated problem are final here, so functions of arguments with known signs can be
        // rewritten, e.g., an absolute value of a nonnegative argument
        auto expression = simplify(simplifyKnownSigns(
            copyNonlinearExpression(sourceObjective->nonlinearExpression.get(), reformulatedProblem)));

        // The signs are reversed before reformulating, so that the reformulations are made for minimization
        if(isSignReversed)
            expression = simplify(std::make_shared<ExpressionNegate>(expression));

        expression = simplify(reformulateNonlinearExpression(expression));

        auto [tmpLinearTerms, tmpQuadraticTerms, tmpMonomialTerms, tmpSignomialTerms, tmpNonlinearExpression,
            tmpConstant] = extractTermsAndConstant(expression, false, false, true, true, true);

        destinationLinearTerms.add(tmpLinearTerms);
        quadraticConstant += tmpConstant;

        if(tmpQuadraticTerms.size() > 0)
        {
            auto [tmpLinearTerms2, tmpQuadraticTerms2, tmpConstant2] = reformulateAndPartitionQuadraticSum(
                tmpQuadraticTerms, false, objectivePartitionQuadraticTermsStrategy, true);

            destinationLinearTerms.add(tmpLinearTerms2);
            destinationQuadraticTerms.add(tmpQuadraticTerms2);
            quadraticConstant += tmpConstant2;
        }

        auto partitionStrategy = static_cast<ES_PartitionNonlinearSums>(
            env->settings->getSetting<int>("Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms"));

        // The remaining nonlinear expression is nullptr if it has been fully extracted
        if(tmpNonlinearExpression && tmpNonlinearExpression->getType() == E_NonlinearExpressionTypes::Sum
            && (partitionStrategy == ES_PartitionNonlinearSums::Always
                || (partitionStrategy == ES_PartitionNonlinearSums::IfConvex
                    && std::dynamic_pointer_cast<ExpressionSum>(tmpNonlinearExpression)
                        ->checkAllForConvexityType(E_Convexity::Convex))))
        {
            // The signs have already been reversed
            destinationLinearTerms.add(
                partitionNonlinearSum(std::dynamic_pointer_cast<ExpressionSum>(tmpNonlinearExpression), false,
                    objectivePartitionQuadraticTermsStrategy, true));
        }
        else
        {
            destinationNonlinearExpression = tmpNonlinearExpression;
        }
    }

    ObjectiveFunctionPtr objective;

    if(destinationNonlinearExpression || destinationMonomialTerms.size() > 0 || destinationSignomialTerms.size() > 0)
    {
        objective = std::make_shared<NonlinearObjectiveFunction>();
    }
    else if(destinationQuadraticTerms.size() > 0)
    {
        objective = std::make_shared<QuadraticObjectiveFunction>();
    }
    else
    {
        objective = std::make_shared<LinearObjectiveFunction>();
    }

    objective->ownerProblem = reformulatedProblem;

    objective->constant
        = isSignReversed ? -sourceProblem->objectiveFunction->constant : sourceProblem->objectiveFunction->constant;
    objective->constant += quadraticConstant;
    objective->direction
        = isSignReversed ? E_ObjectiveFunctionDirection::Minimize : sourceProblem->objectiveFunction->direction;

    if(copyOriginalLinearTerms)
        copyLinearTermsToObjectiveFunction(
            std::dynamic_pointer_cast<LinearObjectiveFunction>(sourceProblem->objectiveFunction)->linearTerms,
            std::dynamic_pointer_cast<LinearObjectiveFunction>(objective), isSignReversed);

    if(destinationLinearTerms.size() > 0)
        std::dynamic_pointer_cast<LinearObjectiveFunction>(objective)->add(destinationLinearTerms);

    if(destinationQuadraticTerms.size() > 0)
        std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective)->add(destinationQuadraticTerms);

    if(destinationMonomialTerms.size() > 0)
        std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective)->add(destinationMonomialTerms);

    if(destinationSignomialTerms.size() > 0)
        std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective)->add(destinationSignomialTerms);

    if(destinationNonlinearExpression)
        std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective)->add(destinationNonlinearExpression);

    if(destinationNonlinearExpression)
    {
        reformulatedProblem->add(std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective));
    }
    else if(destinationQuadraticTerms.size() > 0)
    {
        reformulatedProblem->add(std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective));
    }
    else
    {
        reformulatedProblem->add(std::dynamic_pointer_cast<LinearObjectiveFunction>(objective));
    }
}

void TaskReformulateProblem::createEpigraphConstraint()
{
    double objVarBound = env->settings->getSetting<double>("Model.Variables.NonlinearObjectiveVariable.Bound");

    Interval objectiveBound;

    try
    {
        objectiveBound = sourceProblem->objectiveFunction->getBounds();
    }
    catch(IntervalError&)
    {
        objectiveBound = Interval(-objVarBound, objVarBound);
    }

    objectiveBound = getAuxiliaryVariableBounds(objectiveBound);

    bool isSignReversed = sourceProblem->objectiveFunction->properties.isMaximize;

    // shot_objvar represents the objective value in the reformulated (always-minimize) sense, i.e. -f(x) when
    // the original problem is Maximize. objectiveBound is f(x)'s own interval, so it must be negated and
    // swapped for the sign-reversed case
    Interval objectiveVariableBound
        = isSignReversed ? Interval(-objectiveBound.u(), -objectiveBound.l()) : objectiveBound;

    auto objectiveVariable = std::make_shared<AuxiliaryVariable>(
        "shot_objvar", E_VariableType::Real, objectiveVariableBound.l(), objectiveVariableBound.u());
    auxVariableCounter++;
    objectiveVariable->properties.auxiliaryType = E_AuxiliaryVariableType::NonlinearObjectiveFunction;
    env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::NonlinearObjectiveFunction);

    // The terms are added all at once, since adding them one by one searches the terms added so far for every term
    if(sourceProblem->objectiveFunction->properties.hasLinearTerms)
    {
        LinearTerms linearTerms;

        for(auto& T : std::dynamic_pointer_cast<LinearObjectiveFunction>(sourceProblem->objectiveFunction)->linearTerms)
        {
            linearTerms.push_back(std::make_shared<LinearTerm>(
                T->coefficient, reformulatedProblem->getVariable(T->variable->getIndex())));
        }

        objectiveVariable->linearTerms.add(linearTerms);
    }

    if(sourceProblem->objectiveFunction->properties.hasQuadraticTerms)
    {
        QuadraticTerms quadraticTerms;

        for(auto& T :
            std::dynamic_pointer_cast<QuadraticObjectiveFunction>(sourceProblem->objectiveFunction)->quadraticTerms)
        {
            quadraticTerms.push_back(std::make_shared<QuadraticTerm>(T->coefficient,
                reformulatedProblem->getVariable(T->firstVariable->getIndex()),
                reformulatedProblem->getVariable(T->secondVariable->getIndex())));
        }

        objectiveVariable->quadraticTerms.add(quadraticTerms);
    }

    if(sourceProblem->objectiveFunction->properties.hasMonomialTerms)
    {
        for(auto& T :
            std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction)->monomialTerms)
        {
            objectiveVariable->monomialTerms.add(std::make_shared<MonomialTerm>(T.get(), reformulatedProblem));
        }
    }

    if(sourceProblem->objectiveFunction->properties.hasSignomialTerms)
    {
        for(auto& T :
            std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction)->signomialTerms)
        {
            objectiveVariable->signomialTerms.add(std::make_shared<SignomialTerm>(T.get(), reformulatedProblem));
        }
    }

    if(sourceProblem->objectiveFunction->properties.hasNonlinearExpression)
    {
        // Copied, since the expression belongs to the original problem
        objectiveVariable->nonlinearExpression = copyNonlinearExpression(
            std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction)
                ->nonlinearExpression.get(),
            reformulatedProblem);
    }

    double signfactor = (sourceProblem->objectiveFunction->properties.isMinimize) ? 1.0 : -1.0;

    // Adding new linear objective function
    auto objective = std::make_shared<LinearObjectiveFunction>();
    objective->direction = E_ObjectiveFunctionDirection::Minimize;
    objective->constant = 0.0;

    objective->add(std::make_shared<LinearTerm>(1.0, std::dynamic_pointer_cast<Variable>(objectiveVariable)));

    // Adding the auxiliary objective constraint
    auto constraint = std::make_shared<NonlinearConstraint>(
        "shot_objconstr", SHOT_DBL_MIN, -1.0 * signfactor * sourceProblem->objectiveFunction->constant);

    if(sourceProblem->objectiveFunction->properties.hasLinearTerms)
    {
        copyLinearTermsToConstraint(
            std::dynamic_pointer_cast<LinearObjectiveFunction>(sourceProblem->objectiveFunction)->linearTerms,
            constraint, isSignReversed);
    }

    if(sourceProblem->objectiveFunction->properties.hasQuadraticTerms)
    {
        copyQuadraticTermsToConstraint(
            std::dynamic_pointer_cast<QuadraticObjectiveFunction>(sourceProblem->objectiveFunction)->quadraticTerms,
            constraint, isSignReversed);
    }

    if(sourceProblem->objectiveFunction->properties.hasMonomialTerms)
    {
        copyMonomialTermsToConstraint(
            std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction)->monomialTerms,
            constraint, isSignReversed);
    }

    if(sourceProblem->objectiveFunction->properties.hasSignomialTerms)
    {
        copySignomialTermsToConstraint(
            std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction)->signomialTerms,
            constraint, isSignReversed);
    }

    // The constraint is not reformulated if the convexity of the objective function has been specified by the user,
    // as a constraint with a specified convexity
    auto userConvexity = sourceProblem->objectiveFunction->properties.userFunctionConvexity;

    if(sourceProblem->objectiveFunction->properties.hasNonlinearExpression)
    {
        auto expression = simplify(simplifyKnownSigns(copyNonlinearExpression(
            std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction)
                ->nonlinearExpression.get(),
            reformulatedProblem)));

        if(isSignReversed)
            expression = simplify(std::make_shared<ExpressionNegate>(expression));

        constraint->add(
            (userConvexity == E_Convexity::NotSet) ? reformulateNonlinearExpression(expression) : expression);
    }

    constraint->setFunctionConvexity(isSignReversed ? Utilities::negateConvexity(userConvexity) : userConvexity);

    reformulatedProblem->add(objectiveVariable);
    constraint->add(std::make_shared<LinearTerm>(-1.0, std::dynamic_pointer_cast<Variable>(objectiveVariable)));

    // The constraint is reformulated before it is added to the problem, but the bounds of its terms, e.g., when
    // monomial or signomial terms are partitioned, are calculated from the bounds of the variables in their problem
    constraint->takeOwnership(reformulatedProblem);

    auto reformulatedConstraints = reformulateConstraint(constraint);

    for(auto& RC : reformulatedConstraints)
    {
        reformulatedProblem->add(std::move(RC));
    }

    reformulatedProblem->add(std::move(objective));
}

bool TaskReformulateProblem::isNonlinearWithBothBounds(const NumericConstraintPtr& C)
{
    if(C->valueLHS == SHOT_DBL_MIN || C->valueRHS == SHOT_DBL_MAX)
        return (false);

    // Linear constraints are given to the MIP solver with both bounds
    if(C->properties.classification == E_ConstraintClassification::Linear
        || (!C->properties.hasNonlinearExpression && !C->properties.hasQuadraticTerms && !C->properties.hasMonomialTerms
            && !C->properties.hasSignomialTerms))
        return (false);

    return (true);
}

void TaskReformulateProblem::reformulateConstraints()
{
    // The dual strategy is based on nonlinear constraints of the form f(x) <= U, so a nonlinear constraint
    // L <= f(x) <= U, e.g. an equality constraint, is rewritten as f(x) <= U and -f(x) <= -L. This is done before the
    // constraint is reformulated: the auxiliary variables introduced when partitioning f(x) are only bounded from
    // one direction by their constraints, which gives a valid reformulation of f(x) <= U but not of L <= f(x).
    //
    // The lower sides are added after the original constraints, but before the linearizations added to the original
    // problem by the bound tightening.
    NumericConstraints lowerSides;

    std::set<std::string> usedNames;

    for(auto& C : sourceProblem->numericConstraints)
        usedNames.insert(C->name);

    auto addLowerSides = [&]()
    {
        for(auto& C : lowerSides)
            reformulateLowerSide(C, usedNames);

        lowerSides.clear();
    };

    int firstLinearizationIndex
        = (int)sourceProblem->numericConstraints.size() - sourceProblem->properties.numberOfAddedLinearizations;

    for(auto& C : sourceProblem->numericConstraints)
    {
        if(C->getIndex() == firstLinearizationIndex)
            addLowerSides();

        // A complementarity constraint is replaced by linear constraints with binary variables or SOS1 constraints
        if(complementarityFormulation != ES_ComplementarityFormulation::None)
        {
            if(auto pairs = getComplementarityPairs(C); pairs && reformulateComplementarityConstraint(*pairs))
                continue;
        }

        NumericConstraints reformulatedConstraints;

        bool isQuadraticConstraint = C->properties.classification == E_ConstraintClassification::Quadratic
            || (!C->properties.hasNonlinearExpression && !C->properties.hasMonomialTerms
                && !C->properties.hasSignomialTerms);

        if(!isNonlinearWithBothBounds(C))
        {
            reformulatedConstraints = reformulateConstraint(C);
        }
        else if(isQuadraticConstraint && useNonconvexQuadraticConstraints
            && !requiresIntegerBilinearReformulation(std::dynamic_pointer_cast<QuadraticConstraint>(C)->quadraticTerms))
        {
            // A quadratic constraint with both bounds is nonconvex, also when its quadratic terms are convex, so it
            // can only be given to a MIP solver that supports nonconvex quadratic constraints. It is then copied as
            // it is, without partitioning its terms.
            auto sourceConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(C);

            auto constraint = std::make_shared<QuadraticConstraint>(C->name, C->valueLHS, C->valueRHS);
            constraint->properties.classification = E_ConstraintClassification::Quadratic;
            constraint->ownerProblem = reformulatedProblem;

            copyLinearTermsToConstraint(sourceConstraint->linearTerms, constraint);
            copyQuadraticTermsToConstraint(sourceConstraint->quadraticTerms, constraint);
            constraint->constant += C->constant;
            constraint->setFunctionConvexity(C->properties.userFunctionConvexity);

            reformulatedConstraints.push_back(constraint);
        }
        else
        {
            lowerSides.push_back(C);

            reformulatedConstraints
                = reformulateConstraint(sourceProblem->createConstraintSide(C, E_ConstraintSide::Upper));
        }

        for(auto& RC : reformulatedConstraints)
            reformulatedProblem->add(std::move(RC));
    }

    addLowerSides();
}

std::optional<std::vector<std::pair<VariablePtr, VariablePtr>>> TaskReformulateProblem::getComplementarityPairs(
    const NumericConstraintPtr& C)
{
    if(C->properties.hasNonlinearExpression || C->properties.hasMonomialTerms || C->properties.hasSignomialTerms
        || !C->properties.hasQuadraticTerms)
        return (std::nullopt);

    auto constraint = std::dynamic_pointer_cast<QuadraticConstraint>(C);

    if(!constraint || constraint->linearTerms.size() > 0 || constraint->quadraticTerms.size() == 0)
        return (std::nullopt);

    double lower = C->valueLHS - C->constant;
    double upper = C->valueRHS - C->constant;

    // The sign of each term c * x * y over the bounds: 1 if nonnegative, -1 if nonpositive and 0 if not known
    std::vector<std::pair<VariablePtr, VariablePtr>> pairs;
    std::vector<int> signs;

    for(auto& T : constraint->quadraticTerms)
    {
        if(!T->isBilinear || T->coefficient == 0.0 || T->firstVariable->properties.type != E_VariableType::Real
            || T->secondVariable->properties.type != E_VariableType::Real)
            return (std::nullopt);

        auto first = reformulatedProblem->getVariable(T->firstVariable->getIndex());
        auto second = reformulatedProblem->getVariable(T->secondVariable->getIndex());

        int productSign = 0;

        if((first->lowerBound >= 0.0 && second->lowerBound >= 0.0)
            || (first->upperBound <= 0.0 && second->upperBound <= 0.0))
            productSign = 1;
        else if((first->lowerBound >= 0.0 && second->upperBound <= 0.0)
            || (first->upperBound <= 0.0 && second->lowerBound >= 0.0))
            productSign = -1;

        pairs.emplace_back(first, second);
        signs.push_back(T->coefficient > 0.0 ? productSign : -productSign);
    }

    // A single product equal to zero, whatever the signs of the variables, or terms of the same sign that the side of
    // the constraint at zero forces to zero
    bool isComplementarity = (pairs.size() == 1 && lower == 0.0 && upper == 0.0)
        || (upper == 0.0 && lower <= 0.0 && std::all_of(signs.begin(), signs.end(), [](int s) { return (s == 1); }))
        || (lower == 0.0 && upper >= 0.0 && std::all_of(signs.begin(), signs.end(), [](int s) { return (s == -1); }));

    if(!isComplementarity)
        return (std::nullopt);

    return (pairs);
}

bool TaskReformulateProblem::reformulateComplementarityConstraint(
    const std::vector<std::pair<VariablePtr, VariablePtr>>& pairs)
{
    bool useBinary = complementarityFormulation == ES_ComplementarityFormulation::Binary
        || complementarityFormulation == ES_ComplementarityFormulation::Automatic;

    auto isBinaryPossible = [&](const std::pair<VariablePtr, VariablePtr>& pair)
    {
        return (useBinary && hasBigMBounds(pair.first, maximumComplementarityBigM)
            && hasBigMBounds(pair.second, maximumComplementarityBigM));
    };

    if(!useComplementaritySOS1 && !std::all_of(pairs.begin(), pairs.end(), isBinaryPossible))
    {
        numberOfNonReformulatedComplementarityConstraints++;
        return (false);
    }

    env->output->outputPhase("Reformulate complementarity");

    for(auto& P : pairs)
    {
        if(!complementarityPairs.insert(std::minmax(P.first->getIndex(), P.second->getIndex())).second)
            continue;

        if(isBinaryPossible(P))
            addComplementarityBinary(P.first, P.second);
        else
            addComplementaritySOS1(P.first, P.second);
    }

    return (true);
}

bool TaskReformulateProblem::hasBigMBounds(const VariablePtr& variable, double maximum)
{
    auto isUsable
        = [&](double bound) { return (bound == 0.0 || (std::isfinite(bound) && std::abs(bound) <= maximum)); };

    if(!isUsable(variable->lowerBound) || !isUsable(variable->upperBound))
        return (false);

    // The variables of the reformulated problem do not have the flags for artificial bounds, but those of the original
    // problem have the same indexes
    if(variable->getIndex() < sourceProblem->properties.numberOfVariables)
    {
        auto originalVariable = sourceProblem->getVariable(variable->getIndex());

        if((originalVariable->properties.hasArtificialLowerBound && variable->lowerBound != 0.0)
            || (originalVariable->properties.hasArtificialUpperBound && variable->upperBound != 0.0))
            return (false);
    }

    return (true);
}

void TaskReformulateProblem::addComplementarityBinary(const VariablePtr& first, const VariablePtr& second)
{
    // The binary b is one if x may be nonzero and zero if y may be. Its value in a point is one if |x| >= |y|.
    auto binary = std::make_shared<AuxiliaryVariable>(
        "s_complb_" + std::to_string(auxVariableCounter + 1), E_VariableType::Binary, 0.0, 1.0);
    binary->properties.auxiliaryType = E_AuxiliaryVariableType::Complementarity;
    binary->nonlinearExpression = std::make_shared<ExpressionSum>(
        NonlinearExpressions { std::make_shared<ExpressionAbs>(std::make_shared<ExpressionVariable>(first)),
            std::make_shared<ExpressionNegate>(
                std::make_shared<ExpressionAbs>(std::make_shared<ExpressionVariable>(second))) });
    auxVariableCounter++;
    env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::Complementarity);
    reformulatedProblem->add(binary);

    // lower <= variable + coefficient * b <= upper, for a nonzero coefficient
    auto addRow = [&](const VariablePtr& variable, double coefficient, double lower, double upper)
    {
        if(coefficient == 0.0)
            return;

        auto constraint
            = std::make_shared<LinearConstraint>("s_compl_" + std::to_string(auxConstraintCounter), lower, upper);
        auxConstraintCounter++;

        constraint->add(std::make_shared<LinearTerm>(1.0, variable));
        constraint->add(std::make_shared<LinearTerm>(coefficient, binary));
        reformulatedProblem->add(std::move(constraint));
    };

    // x - xU * b <= 0 and x - xL * b >= 0
    addRow(first, -first->upperBound, SHOT_DBL_MIN, 0.0);
    addRow(first, -first->lowerBound, 0.0, SHOT_DBL_MAX);

    // y + yU * b <= yU and y + yL * b >= yL
    addRow(second, second->upperBound, SHOT_DBL_MIN, second->upperBound);
    addRow(second, second->lowerBound, second->lowerBound, SHOT_DBL_MAX);
}

void TaskReformulateProblem::addComplementaritySOS1(const VariablePtr& first, const VariablePtr& second)
{
    // Some MIP solvers require distinct weights
    reformulatedProblem->add(
        std::make_shared<SpecialOrderedSet>(E_SOSType::One, Variables { first, second }, VectorDouble { 1.0, 2.0 }));
    env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::ComplementaritySOS1);
}

bool TaskReformulateProblem::reformulateSpecialOrderedSet1(const SpecialOrderedSetPtr& set, int setIndex)
{
    Variables variables;
    variables.reserve(set->variables.size());

    for(auto& V : set->variables)
        variables.push_back(reformulatedProblem->getVariable(V->getIndex()));

    // Without another way to give the set to the MIP solver, any finite bound is used as a big-M value
    for(auto& V : variables)
    {
        if(!hasBigMBounds(V, SHOT_DBL_MAX))
        {
            env->output->outputInfo(fmt::format(" SOS1 set {} is not replaced with binaries: variable '{}' has no "
                                                "finite bounds.",
                setIndex, V->name));
            return (false);
        }
    }

    env->output->outputPhase("Reformulate special ordered sets");

    LinearTerms binaryTerms;
    binaryTerms.takeOwnership(reformulatedProblem);

    for(auto& V : variables)
    {
        // A variable fixed at zero is never the nonzero one
        if(V->lowerBound == 0.0 && V->upperBound == 0.0)
            continue;

        if(V->properties.type == E_VariableType::Binary)
        {
            binaryTerms.add(std::make_shared<LinearTerm>(1.0, V));
            continue;
        }

        // The binary is one in a point if the variable is larger in absolute value than the others together, so that
        // at most one binary is one and it is zero if all the variables are
        NonlinearExpressions absoluteValues;
        absoluteValues.push_back(std::make_shared<ExpressionAbs>(std::make_shared<ExpressionVariable>(V)));

        for(auto& O : variables)
        {
            if(O != V)
            {
                absoluteValues.push_back(std::make_shared<ExpressionNegate>(
                    std::make_shared<ExpressionAbs>(std::make_shared<ExpressionVariable>(O))));
            }
        }

        auto binary = std::make_shared<AuxiliaryVariable>(
            "s_sos1b_" + std::to_string(auxVariableCounter + 1), E_VariableType::Binary, 0.0, 1.0);
        binary->properties.auxiliaryType = E_AuxiliaryVariableType::SpecialOrderedSet1;
        binary->nonlinearExpression = std::make_shared<ExpressionSum>(absoluteValues);
        auxVariableCounter++;
        env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::SpecialOrderedSet1);
        reformulatedProblem->add(binary);

        // x - xU * b <= 0 and x - xL * b >= 0, for a nonzero bound
        for(auto [bound, isUpper] : { std::pair(V->upperBound, true), std::pair(V->lowerBound, false) })
        {
            if(bound == 0.0)
                continue;

            auto constraint = std::make_shared<LinearConstraint>("s_sos1_" + std::to_string(auxConstraintCounter),
                isUpper ? SHOT_DBL_MIN : 0.0, isUpper ? 0.0 : SHOT_DBL_MAX);
            auxConstraintCounter++;

            constraint->add(std::make_shared<LinearTerm>(1.0, V));
            constraint->add(std::make_shared<LinearTerm>(-bound, binary));
            reformulatedProblem->add(std::move(constraint));
        }

        binaryTerms.add(std::make_shared<LinearTerm>(1.0, binary));
    }

    // With one binary, there is nothing to choose between
    if(binaryTerms.size() > 1)
    {
        auto constraint
            = std::make_shared<LinearConstraint>("s_sos1_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 1.0);
        auxConstraintCounter++;

        constraint->add(binaryTerms);
        reformulatedProblem->add(std::move(constraint));
    }

    return (true);
}

void TaskReformulateProblem::reformulateLowerSide(const NumericConstraintPtr& C, std::set<std::string>& usedNames)
{
    auto lowerSide = sourceProblem->createConstraintSide(C, E_ConstraintSide::Lower);

    // The name must be unique, since constraints are matched by name when hyperplanes are reused in another problem
    lowerSide->name = C->name + "_rf";

    while(!usedNames.insert(lowerSide->name).second)
        lowerSide->name += "_rf";

    for(auto& RC : reformulateConstraint(lowerSide))
        reformulatedProblem->add(std::move(RC));
}

NumericConstraints TaskReformulateProblem::reformulateConstraint(NumericConstraintPtr C)
{
    double valueLHS = std::dynamic_pointer_cast<NumericConstraint>(C)->valueLHS;
    double valueRHS = std::dynamic_pointer_cast<NumericConstraint>(C)->valueRHS;
    double constant = std::dynamic_pointer_cast<NumericConstraint>(C)->constant;

    if(C->properties.classification == E_ConstraintClassification::Linear
        || (!C->properties.hasNonlinearExpression && !C->properties.hasQuadraticTerms && !C->properties.hasMonomialTerms
            && !C->properties.hasSignomialTerms))
    {
        // Linear constraint
        LinearConstraintPtr constraint = std::make_shared<LinearConstraint>(C->name, valueLHS, valueRHS);
        constraint->properties.classification = E_ConstraintClassification::Linear;
        constraint->ownerProblem = reformulatedProblem;
        auto sourceConstraint = std::dynamic_pointer_cast<LinearConstraint>(C);

        copyLinearTermsToConstraint(sourceConstraint->linearTerms, constraint);
        constraint->constant += constant;

        return (NumericConstraints({ constraint }));
    }

    bool isQuadraticConstraint = C->properties.classification == E_ConstraintClassification::Quadratic
        || (!C->properties.hasNonlinearExpression && !C->properties.hasMonomialTerms
            && !C->properties.hasSignomialTerms);

    bool isFunctionConvexityUserSpecified = C->properties.userFunctionConvexity != E_Convexity::NotSet;

    // The eigenvalues are not calculated when the convexity is specified by the user, but they are needed below to
    // decide whether the MIP solver can be given the quadratic terms
    if(isQuadraticConstraint && isFunctionConvexityUserSpecified)
        std::dynamic_pointer_cast<QuadraticConstraint>(C)->quadraticTerms.getConvexity();

    if(isQuadraticConstraint
        && !requiresIntegerBilinearReformulation(std::dynamic_pointer_cast<QuadraticConstraint>(C)->quadraticTerms)
        && (useNonconvexQuadraticConstraints
            || (C->properties.convexity == E_Convexity::Convex
                && ((useConvexQuadraticConstraints
                        && std::dynamic_pointer_cast<QuadraticConstraint>(C)->quadraticTerms.minEigenValue >= 0.0)
                    || (useConvexQuadraticConstraintsWithinTolerance
                        && std::dynamic_pointer_cast<QuadraticConstraint>(C)
                            ->quadraticTerms.minEigenValueWithinTolerance)))))
    {
        // Quadratic constraint (not considered as nonlinear)
        QuadraticConstraintPtr constraint = std::make_shared<QuadraticConstraint>(C->name, valueLHS, valueRHS);
        constraint->properties.classification = E_ConstraintClassification::Quadratic;
        constraint->ownerProblem = reformulatedProblem;
        auto sourceConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(C);

        copyLinearTermsToConstraint(sourceConstraint->linearTerms, constraint);
        copyQuadraticTermsToConstraint(sourceConstraint->quadraticTerms, constraint);

        constraint->constant += constant;
        constraint->setFunctionConvexity(C->properties.userFunctionConvexity);

        return (NumericConstraints({ constraint }));
    }

    if(isFunctionConvexityUserSpecified)
        return (NumericConstraints({ copyConstraintWithUserSpecifiedConvexity(C) }));

    if(isQuadraticConstraint && useSecondOrderConeReformulation)
    {
        if(auto cone = std::dynamic_pointer_cast<QuadraticConstraint>(C)->getSecondOrderCone())
            return (NumericConstraints({ reformulateSecondOrderCone(C, *cone) }));
    }

    // Constraint is to be regarded as nonlinear

    // The auxiliary variables introduced below are only bounded from one direction by their constraints, which is
    // only valid for a constraint f(x) <= U. A constraint with a lower bound is rewritten before it is given here.
    assert(valueLHS == SHOT_DBL_MIN);

    bool copyOriginalNonlinearExpression = false;

    // These will be added to the new constraint, and their signs have been altered
    LinearTerms destinationLinearTerms;
    destinationLinearTerms.takeOwnership(reformulatedProblem);
    QuadraticTerms destinationQuadraticTerms;
    destinationQuadraticTerms.takeOwnership(reformulatedProblem);
    MonomialTerms destinationMonomialTerms;
    destinationMonomialTerms.takeOwnership(reformulatedProblem);
    SignomialTerms destinationSignomialTerms;
    destinationSignomialTerms.takeOwnership(reformulatedProblem);

    // Needs to take ownership of the terms already, otherwise we cannot access the problem from within the term
    destinationLinearTerms.takeOwnership(reformulatedProblem);
    destinationQuadraticTerms.takeOwnership(reformulatedProblem);
    destinationMonomialTerms.takeOwnership(reformulatedProblem);
    destinationSignomialTerms.takeOwnership(reformulatedProblem);

    bool isSignReversed = false;

    auto partitionQuadraticTermsStrategy = static_cast<ES_PartitionNonlinearSums>(
        env->settings->getSetting<int>("Model.Reformulation.Constraint.PartitionQuadraticTerms"));

    if(C->properties.hasLinearTerms)
    {
        LinearTerms copiedTerms;

        // The terms refer to the variables of the original problem
        for(auto& T : std::dynamic_pointer_cast<LinearConstraint>(C)->linearTerms)
            copiedTerms.push_back(std::make_shared<LinearTerm>(
                T->coefficient, reformulatedProblem->getVariable(T->variable->getIndex())));

        destinationLinearTerms.add(copiedTerms);
    }

    if(C->properties.hasQuadraticTerms)
    {
        auto sourceConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(C);

        auto [tmpLinearTerms, tmpQuadraticTerms, tmpConstant] = reformulateAndPartitionQuadraticSum(
            sourceConstraint->quadraticTerms, isSignReversed, partitionQuadraticTermsStrategy, false);

        destinationLinearTerms.add(tmpLinearTerms);
        destinationQuadraticTerms.add(tmpQuadraticTerms);
        constant += tmpConstant;
    }

    if(C->properties.hasMonomialTerms)
    {
        auto sourceConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(C);

        // The monomials that are not reformulated, i.e., all of them if binary monomials are not reformulated
        MonomialTerms remainingMonomialTerms;

        if(env->settings->getSetting<int>("Model.Reformulation.Monomials.Formulation")
            != static_cast<int>(ES_ReformulationBinaryMonomials::None))
        {
            auto [tmpLinearTerms, tmpMonomialTerms]
                = reformulateMonomialSum(sourceConstraint->monomialTerms, isSignReversed);

            // The linear terms replacing the reformulated monomials must be kept also when some monomials remain
            destinationLinearTerms.add(tmpLinearTerms);
            remainingMonomialTerms = tmpMonomialTerms;
        }
        else
        {
            remainingMonomialTerms = sourceConstraint->monomialTerms;
        }

        if(static_cast<ES_PartitionNonlinearSums>(
               env->settings->getSetting<int>("Model.Reformulation.Constraint.PartitionNonlinearTerms"))
                == ES_PartitionNonlinearSums::Always
            && remainingMonomialTerms.size() > 1)
        {
            auto tmpLinearTerms = partitionMonomialTerms(remainingMonomialTerms, isSignReversed);
            destinationLinearTerms.add(tmpLinearTerms);
        }
        else // Monomials are always nonconvex
        {
            for(auto& T : remainingMonomialTerms)
                destinationMonomialTerms.add(std::make_shared<MonomialTerm>(T.get(), reformulatedProblem));
        }
    }

    if(C->properties.hasSignomialTerms)
    {
        auto sourceConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(C);

        if(static_cast<ES_PartitionNonlinearSums>(
               env->settings->getSetting<int>("Model.Reformulation.Constraint.PartitionNonlinearTerms"))
                == ES_PartitionNonlinearSums::Always
            && sourceConstraint->signomialTerms.size() > 1)
        {
            auto tmpLinearTerms = partitionSignomialTerms(sourceConstraint->signomialTerms, isSignReversed);
            destinationLinearTerms.add(tmpLinearTerms);
        }
        else if(static_cast<ES_PartitionNonlinearSums>(
                    env->settings->getSetting<int>("Model.Reformulation.Constraint.PartitionNonlinearTerms"))
                == ES_PartitionNonlinearSums::IfConvex
            && sourceConstraint->signomialTerms.size() > 1)
        {
            bool areAllConvex = false;

            if(!isSignReversed && sourceConstraint->signomialTerms.checkAllForConvexityType(E_Convexity::Convex))
                areAllConvex = true;
            else if(isSignReversed && sourceConstraint->signomialTerms.checkAllForConvexityType(E_Convexity::Concave))
                areAllConvex = true;

            if(areAllConvex)
            {
                auto tmpLinearTerms = partitionSignomialTerms(sourceConstraint->signomialTerms, isSignReversed);
                destinationLinearTerms.add(tmpLinearTerms);
            }
            else
            {
                for(auto& T : sourceConstraint->signomialTerms)
                    destinationSignomialTerms.add(std::make_shared<SignomialTerm>(T.get(), reformulatedProblem));
            }
        }
        else
        {
            for(auto& T : sourceConstraint->signomialTerms)
                destinationSignomialTerms.add(std::make_shared<SignomialTerm>(T.get(), reformulatedProblem));
        }
    }

    NonlinearExpressionPtr destinationExpression;

    if(C->properties.hasNonlinearExpression)
    {
        auto sourceConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(C);

        // Now trying to reformulate the nonlinear expression
        // As for the objective function, functions of arguments with known signs are rewritten first
        auto reformulatedExpression = simplify(reformulateNonlinearExpression(simplify(simplifyKnownSigns(
            copyNonlinearExpression(sourceConstraint->nonlinearExpression.get(), reformulatedProblem)))));

        auto [tmpLinearTerms, tmpQuadraticTerms, tmpMonomialTerms, tmpSignomialTerms, tmpNonlinearExpression,
            tmpConstant] = extractTermsAndConstant(reformulatedExpression, true, true, true, true, true);

        // The constant part extracted from the nonlinear expression must be kept, otherwise it is silently lost.
        // This e.g. happens when a subexpression is constant folded because all its variables are fixed.
        constant += tmpConstant;

        if(tmpLinearTerms.size() > 0)
            destinationLinearTerms.add(tmpLinearTerms);

        if(tmpQuadraticTerms.size() > 0)
        {
            auto [tmpLinearTerms2, tmpQuadraticTerms2, tmpConstant2] = reformulateAndPartitionQuadraticSum(
                tmpQuadraticTerms, isSignReversed, partitionQuadraticTermsStrategy, false);

            destinationLinearTerms.add(tmpLinearTerms2);
            destinationQuadraticTerms.add(tmpQuadraticTerms2);
            constant += tmpConstant2;
        }

        if(tmpMonomialTerms.size() > 0)
            destinationMonomialTerms.add(tmpMonomialTerms);

        if(tmpSignomialTerms.size() > 0)
            destinationSignomialTerms.add(tmpSignomialTerms);

        destinationExpression = tmpNonlinearExpression;
    }

    if(destinationExpression)
    {
        if(static_cast<ES_PartitionNonlinearSums>(
               env->settings->getSetting<int>("Model.Reformulation.Constraint.PartitionNonlinearTerms"))
                == ES_PartitionNonlinearSums::Always
            && destinationExpression->getType() == E_NonlinearExpressionTypes::Sum)
        {
            auto tmpLinearTerms = partitionNonlinearSum(std::dynamic_pointer_cast<ExpressionSum>(destinationExpression),
                isSignReversed, partitionQuadraticTermsStrategy, false);
            destinationLinearTerms.add(tmpLinearTerms);
        }
        else if(static_cast<ES_PartitionNonlinearSums>(
                    env->settings->getSetting<int>("Model.Reformulation.Constraint.PartitionNonlinearTerms"))
                == ES_PartitionNonlinearSums::IfConvex
            && destinationExpression->getType() == E_NonlinearExpressionTypes::Sum)
        {
            auto sum = std::dynamic_pointer_cast<ExpressionSum>(destinationExpression);
            bool areAllConvex = false;

            if(!isSignReversed && sum->checkAllForConvexityType(E_Convexity::Convex))
                areAllConvex = true;
            else if(isSignReversed && sum->checkAllForConvexityType(E_Convexity::Concave))
                areAllConvex = true;

            if(areAllConvex)
            {
                auto tmpLinearTerms
                    = partitionNonlinearSum(sum, isSignReversed, partitionQuadraticTermsStrategy, false);
                destinationLinearTerms.add(tmpLinearTerms);
            }
            else
            {
                copyOriginalNonlinearExpression = true;
            }
        }
        else if(destinationExpression->getType() == E_NonlinearExpressionTypes::Constant
            && std::dynamic_pointer_cast<ExpressionConstant>(destinationExpression)->constant == 0.0)
        {
            // Nonlinear expression is constant zero
        }
        else
        {
            copyOriginalNonlinearExpression = true;
        }
    }

    NumericConstraints resultingConstraints;
    NumericConstraintPtr constraint;

    bool isBilinearInverseReformulated = false;

    auto bilinearInverseStrategy = static_cast<ES_ReformulateBilinearInverse>(
        env->settings->getSetting<int>("Model.Reformulation.Bilinear.InverseFormulation"));

    if(bilinearInverseStrategy != ES_ReformulateBilinearInverse::None && !copyOriginalNonlinearExpression
        && destinationMonomialTerms.size() == 0 && destinationSignomialTerms.size() == 0
        && destinationLinearTerms.size() == 0 && destinationQuadraticTerms.size() == 1
        && destinationQuadraticTerms[0]->coefficient < 0.0
        && destinationQuadraticTerms[0]->firstVariable != destinationQuadraticTerms[0]->secondVariable
        && valueLHS == SHOT_DBL_MIN && valueRHS - constant < 0.0)
    // We can perhaps use the transformation for terms of the type  q * x1 * x2 <= d, q,d < 0
    {
        auto firstVariable = reformulatedProblem->getVariable(destinationQuadraticTerms[0]->firstVariable->getIndex());
        auto secondVariable
            = reformulatedProblem->getVariable(destinationQuadraticTerms[0]->secondVariable->getIndex());

        if(firstVariable->lowerBound > 0.0 || secondVariable->lowerBound > 0.0)
        {
            // The constraint is x1 * x2 >= k with k > 0, which for x1 > 0 is k / x1 - x2 <= 0. This is convex and
            // gives the same feasible set. Then also x2 >= k / x1 > 0, so x1 and x2 can be swapped if x2 > 0. With
            // one constraint, the variable with the largest lower bound is the denominator, as its gradients are
            // the smallest.
            double k = (valueRHS - constant) / destinationQuadraticTerms[0]->coefficient;

            auto createInverseConstraint = [&](std::string name, VariablePtr denominator, VariablePtr other)
            {
                auto inverseConstraint = std::make_shared<NonlinearConstraint>(name, SHOT_DBL_MIN, 0.0);
                inverseConstraint->properties.classification = E_ConstraintClassification::Nonlinear;
                inverseConstraint->ownerProblem = reformulatedProblem;
                inverseConstraint->add(std::make_shared<LinearTerm>(-1.0, other));
                inverseConstraint->add(std::make_shared<ExpressionDivide>(
                    std::make_shared<ExpressionConstant>(k), std::make_shared<ExpressionVariable>(denominator)));

                return (inverseConstraint);
            };

            if(secondVariable->lowerBound > firstVariable->lowerBound)
                std::swap(firstVariable, secondVariable);

            constraint = createInverseConstraint(C->name, firstVariable, secondVariable);

            if(bilinearInverseStrategy == ES_ReformulateBilinearInverse::BothConstraints
                && secondVariable->lowerBound > 0.0)
            {
                resultingConstraints.push_back(createInverseConstraint(
                    "s_rbilinv_" + std::to_string(auxConstraintCounter), secondVariable, firstVariable));
                auxConstraintCounter++;
            }

            destinationQuadraticTerms.clear();
            constant = 0.0;
            isBilinearInverseReformulated = true;
        }
    }

    if(isBilinearInverseReformulated)
    {
        // The constraint has already been created
    }
    else if(copyOriginalNonlinearExpression || destinationMonomialTerms.size() > 0)
    // We have a nonlinear constraint
    {
        constraint = std::make_shared<NonlinearConstraint>(C->name, valueLHS, valueRHS);
        constraint->properties.classification = E_ConstraintClassification::Nonlinear;
        constraint->ownerProblem = reformulatedProblem;
    }
    else if(destinationSignomialTerms.size() > 0)
    {
        bool transformed = false;

        if(destinationSignomialTerms.size() == 1 && destinationQuadraticTerms.size() == 0
            && destinationLinearTerms.size() == 0 && destinationSignomialTerms[0]->elements.size() > 1
            && destinationSignomialTerms[0]->coefficient < 0.0 && valueLHS == SHOT_DBL_MIN && valueRHS - constant < 0.0)
        // We can perhaps use the transformation for terms of the type  c * x1^p1 * ... xn^pn <= d, c,d < 0
        {
            if(std::all_of(destinationSignomialTerms[0]->elements.begin(), destinationSignomialTerms[0]->elements.end(),
                   [](SignomialElementPtr E) { return (E->power > 0.0 && E->variable->lowerBound > 0.0); }))
            {
                // All powers are positive and the variables positive, so c * x1^p1 * ... * xn^pn <= d is
                // x1^p1 * ... * xn^pn >= d / c, i.e. -p1 * log(x1) - ... - pn * log(xn) <= -log(d / c), where the
                // constant of the constraint is moved to d

                double remainingRHS = -std::log((valueRHS - constant) / destinationSignomialTerms[0]->coefficient);
                constant = 0.0;

                constraint = std::make_shared<LinearConstraint>(C->name, SHOT_DBL_MIN, remainingRHS);
                constraint->properties.classification = E_ConstraintClassification::Linear;
                constraint->ownerProblem = reformulatedProblem;

                for(auto& E : destinationSignomialTerms[0]->elements)
                {
                    auto auxVariable
                        = std::make_shared<AuxiliaryVariable>("s_rnsig_" + std::to_string(auxVariableCounter + 1),
                            E_VariableType::Real, -E->power * std::log(E->variable->upperBound), SHOT_DBL_MAX);

                    auxVariable->properties.auxiliaryType = E_AuxiliaryVariableType::NonlinearExpressionPartitioning;
                    auxVariableCounter++;
                    env->results->increaseAuxiliaryVariableCounter(
                        E_AuxiliaryVariableType::NonlinearExpressionPartitioning);

                    reformulatedProblem->add(auxVariable);
                    destinationLinearTerms.add(std::make_shared<LinearTerm>(1.0, auxVariable));

                    auto auxConstraint = std::make_shared<NonlinearConstraint>(
                        "s_rnsig_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
                    auxConstraint->add(std::make_shared<LinearTerm>(-1.0, auxVariable));

                    auxConstraint->properties.classification = E_ConstraintClassification::Nonlinear;
                    auxConstraintCounter++;

                    NonlinearExpressionPtr expression
                        = std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(-E->power),
                            std::make_shared<ExpressionLog>(std::make_shared<ExpressionVariable>(
                                reformulatedProblem->getVariable(E->variable->getIndex()))));

                    auxConstraint->add(std::move(expression));
                    auxVariable->nonlinearExpression = auxConstraint->nonlinearExpression;

                    resultingConstraints.push_back(std::move(auxConstraint));
                }

                destinationSignomialTerms.clear();
                transformed = true;
            }
        }
        else if(destinationSignomialTerms.size() == 1 && destinationQuadraticTerms.size() == 0
            && destinationLinearTerms.size() == 1 && destinationSignomialTerms[0]->elements.size() > 1
            && destinationSignomialTerms[0]->coefficient > 0.0 && destinationLinearTerms[0]->coefficient < 0
            && valueLHS == SHOT_DBL_MIN && valueRHS - constant == 0.0)
        // We can perhaps use the transformation for terms of the type  c * x1^p1 * ... xn^pn <= y, c > 0
        {
            if(std::all_of(destinationSignomialTerms[0]->elements.begin(), destinationSignomialTerms[0]->elements.end(),
                   [](SignomialElementPtr E) { return (E->power < 0.0 && E->variable->lowerBound > 0.0); }))
            {
                // All powers are negative and the variables positive, so c * x1^p1 * ... * xn^pn + a * y <= 0 with
                // a < 0 is p1 * log(x1) + ... + pn * log(xn) - log(y) <= log(-a) - log(c)

                double remainingRHS = std::log(-destinationLinearTerms[0]->coefficient)
                    - std::log(destinationSignomialTerms[0]->coefficient);
                constant = 0.0;

                constraint = std::make_shared<LinearConstraint>(C->name, SHOT_DBL_MIN, remainingRHS);
                constraint->properties.classification = E_ConstraintClassification::Linear;
                constraint->ownerProblem = reformulatedProblem;

                for(auto& E : destinationSignomialTerms[0]->elements)
                {
                    // The bounds of p * log(x), which are finite at the lower bound since it is positive
                    double valueAtLowerBound = E->power * std::log(E->variable->lowerBound);
                    double valueAtUpperBound = (E->variable->upperBound < SHOT_DBL_MAX)
                        ? E->power * std::log(E->variable->upperBound)
                        : SHOT_DBL_MIN;

                    auto auxVariable = std::make_shared<AuxiliaryVariable>(
                        "s_rpsig_" + std::to_string(auxVariableCounter + 1), E_VariableType::Real,
                        std::min(valueAtLowerBound, valueAtUpperBound), std::max(valueAtLowerBound, valueAtUpperBound));

                    auxVariable->properties.auxiliaryType = E_AuxiliaryVariableType::NonlinearExpressionPartitioning;
                    auxVariableCounter++;
                    env->results->increaseAuxiliaryVariableCounter(
                        E_AuxiliaryVariableType::NonlinearExpressionPartitioning);

                    reformulatedProblem->add(auxVariable);

                    std::dynamic_pointer_cast<LinearConstraint>(constraint)
                        ->add(std::make_shared<LinearTerm>(1.0, auxVariable));

                    auto auxConstraint = std::make_shared<NonlinearConstraint>(
                        "s_rpsig_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
                    auxConstraint->add(std::make_shared<LinearTerm>(-1.0, auxVariable));

                    auxConstraint->properties.classification = E_ConstraintClassification::Nonlinear;
                    auxConstraint->ownerProblem = reformulatedProblem;
                    auxConstraintCounter++;

                    NonlinearExpressionPtr expression
                        = std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(E->power),
                            std::make_shared<ExpressionLog>(std::make_shared<ExpressionVariable>(
                                reformulatedProblem->getVariable(E->variable->getIndex()))));

                    auxConstraint->add(std::move(expression));
                    auxVariable->nonlinearExpression = auxConstraint->nonlinearExpression;

                    resultingConstraints.push_back(std::move(auxConstraint));
                }

                auto linearVariable = reformulatedProblem->getVariable(destinationLinearTerms[0]->variable->getIndex());

                // The bound of -log(y) is only finite at a positive upper bound
                double auxLowerBound = (linearVariable->upperBound > 0.0 && linearVariable->upperBound < SHOT_DBL_MAX)
                    ? -std::log(linearVariable->upperBound)
                    : SHOT_DBL_MIN;

                auto auxVariable
                    = std::make_shared<AuxiliaryVariable>("s_rpsig_" + std::to_string(auxVariableCounter + 1),
                        E_VariableType::Real, auxLowerBound, SHOT_DBL_MAX);

                auxVariable->properties.auxiliaryType = E_AuxiliaryVariableType::NonlinearExpressionPartitioning;
                auxVariableCounter++;
                env->results->increaseAuxiliaryVariableCounter(
                    E_AuxiliaryVariableType::NonlinearExpressionPartitioning);

                reformulatedProblem->add(auxVariable);

                std::dynamic_pointer_cast<LinearConstraint>(constraint)
                    ->add(std::make_shared<LinearTerm>(1.0, auxVariable));

                auto auxConstraint = std::make_shared<NonlinearConstraint>(
                    "s_rpsig_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
                auxConstraint->add(std::make_shared<LinearTerm>(-1.0, auxVariable));

                auxConstraint->properties.classification = E_ConstraintClassification::Nonlinear;
                auxConstraintCounter++;

                NonlinearExpressionPtr expression = std::make_shared<ExpressionNegate>(
                    std::make_shared<ExpressionLog>(std::make_shared<ExpressionVariable>(linearVariable)));

                auxConstraint->add(std::move(expression));
                auxVariable->nonlinearExpression = auxConstraint->nonlinearExpression;

                resultingConstraints.push_back(std::move(auxConstraint));

                destinationLinearTerms.clear();
                destinationSignomialTerms.clear();
                transformed = true;
            }
        }

        if(!transformed)
        {
            constraint = std::make_shared<NonlinearConstraint>(C->name, valueLHS, valueRHS);
            constraint->properties.classification = E_ConstraintClassification::Nonlinear;
            constraint->ownerProblem = reformulatedProblem;
        }
    }
    else if(destinationQuadraticTerms.size() == 0)
    // We have a linear constraint
    {
        constraint = std::make_shared<LinearConstraint>(C->name, valueLHS, valueRHS);
        constraint->properties.classification = E_ConstraintClassification::Linear;
        constraint->ownerProblem = reformulatedProblem;
    }
    else if(!useConvexQuadraticConstraints)
    // We have a quadratic constraint, but it will be considered as nonlinear since the user demands it
    {
        constraint = std::make_shared<NonlinearConstraint>(C->name, valueLHS, valueRHS);
        constraint->properties.classification = E_ConstraintClassification::QuadraticConsideredAsNonlinear;
        constraint->ownerProblem = reformulatedProblem;
    }
    else if(destinationQuadraticTerms.getConvexity() != E_Convexity::Convex && !useNonconvexQuadraticConstraints)
    // We have a quadratic constraint, but it will be considered as nonlinear since it is nonconvex
    {
        constraint = std::make_shared<NonlinearConstraint>(C->name, valueLHS, valueRHS);
        constraint->properties.classification = E_ConstraintClassification::QuadraticConsideredAsNonlinear;
        constraint->ownerProblem = reformulatedProblem;
    }
    else
    // We have quadratic constraint
    {
        constraint = std::make_shared<QuadraticConstraint>(C->name, valueLHS, valueRHS);
        constraint->properties.classification = E_ConstraintClassification::Quadratic;
        constraint->ownerProblem = reformulatedProblem;
    }

    constraint->constant += constant;

    if(destinationLinearTerms.size() > 0)
        std::dynamic_pointer_cast<LinearConstraint>(constraint)->add(destinationLinearTerms);

    if(destinationQuadraticTerms.size() > 0)
        std::dynamic_pointer_cast<QuadraticConstraint>(constraint)->add(destinationQuadraticTerms);

    if(destinationMonomialTerms.size() > 0)
        std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->add(destinationMonomialTerms);

    if(destinationSignomialTerms.size() > 0)
        std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->add(destinationSignomialTerms);

    if(copyOriginalNonlinearExpression)
    {
        auto sourceConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(C);

        if(isSignReversed)
            std::dynamic_pointer_cast<NonlinearConstraint>(constraint)
                ->add(simplify(std::make_shared<ExpressionNegate>(destinationExpression)));
        else
            std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->add(destinationExpression);
    }

    resultingConstraints.insert(resultingConstraints.begin(), constraint);

    return (NumericConstraints({ resultingConstraints }));
}

void TaskReformulateProblem::copyObjectiveFunctionWithUserSpecifiedConvexity()
{
    auto sourceObjective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(sourceProblem->objectiveFunction);
    auto sourceNonlinear = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction);

    // The reformulated objective function is minimized, as in reformulateObjectiveFunction()
    bool isSignReversed = sourceObjective->properties.isMaximize;

    // Also an objective function with only quadratic terms is nonlinear, since it could not be given to the MIP solver
    auto objective = std::make_shared<NonlinearObjectiveFunction>();
    objective->ownerProblem = reformulatedProblem;
    objective->direction = E_ObjectiveFunctionDirection::Minimize;

    copyLinearTermsToObjectiveFunction(sourceObjective->linearTerms, objective, isSignReversed);
    copyQuadraticTermsToObjectiveFunction(sourceObjective->quadraticTerms, objective, isSignReversed);

    if(sourceNonlinear)
    {
        for(auto& T : sourceNonlinear->monomialTerms)
        {
            auto monomialTerm = std::make_shared<MonomialTerm>(T.get(), reformulatedProblem);

            if(isSignReversed)
                monomialTerm->coefficient *= -1.0;

            objective->add(monomialTerm);
        }

        for(auto& T : sourceNonlinear->signomialTerms)
            objective->add(copySignomialTerm(T, isSignReversed, reformulatedProblem));

        if(sourceNonlinear->nonlinearExpression)
        {
            auto expression = copyNonlinearExpression(sourceNonlinear->nonlinearExpression.get(), reformulatedProblem);

            if(isSignReversed)
                expression = simplify(std::make_shared<ExpressionNegate>(expression));

            objective->add(expression);
        }
    }

    // The constant already contains the terms of the fixed variables, which were added when copying the terms
    objective->constant += isSignReversed ? -sourceObjective->constant : sourceObjective->constant;

    auto userConvexity = sourceObjective->properties.userFunctionConvexity;
    objective->setFunctionConvexity(isSignReversed ? Utilities::negateConvexity(userConvexity) : userConvexity);

    reformulatedProblem->add(std::move(objective));
}

NumericConstraintPtr TaskReformulateProblem::reformulateSecondOrderCone(
    const NumericConstraintPtr& C, const SecondOrderCone& cone)
{
    env->output->outputPhase("Reformulate second-order cone");

    // The cone ||(f_1(x), ..., f_k(x))|| <= g(x) is written as sqrt(f_1(x)^2 + ... + f_k(x)^2) - g(x) <= 0. The squares
    // under the square root are always in a sum, also when there is only one, since the norm is detected as convex
    // from the squares in a sum.
    auto getVariable = [&](const VariablePtr& variable)
    { return (std::make_shared<ExpressionVariable>(reformulatedProblem->getVariable(variable->getIndex()))); };

    NonlinearExpressions squares;

    for(auto& argument : cone.normArguments)
    {
        // a*x is squared as a^2*x^2, and other functions as (sum_j a_j*x_j + b)^2
        if(argument.terms.size() == 1 && argument.constant == 0.0)
        {
            auto& [coefficient, variable] = argument.terms.front();

            squares.add(
                std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(coefficient * coefficient),
                    std::make_shared<ExpressionSquare>(getVariable(variable))));

            continue;
        }

        NonlinearExpressions affineTerms;

        for(auto& [coefficient, variable] : argument.terms)
        {
            if(coefficient == 1.0)
                affineTerms.add(getVariable(variable));
            else
                affineTerms.add(std::make_shared<ExpressionProduct>(
                    std::make_shared<ExpressionConstant>(coefficient), getVariable(variable)));
        }

        if(argument.constant != 0.0)
            affineTerms.add(std::make_shared<ExpressionConstant>(argument.constant));

        squares.add(std::make_shared<ExpressionSquare>(std::make_shared<ExpressionSum>(affineTerms)));
    }

    auto constraint = std::make_shared<NonlinearConstraint>(C->name, SHOT_DBL_MIN, 0.0);
    constraint->properties.classification = E_ConstraintClassification::Nonlinear;
    constraint->ownerProblem = reformulatedProblem;

    for(auto& [coefficient, variable] : cone.upperBound.terms)
        constraint->add(
            std::make_shared<LinearTerm>(-coefficient, reformulatedProblem->getVariable(variable->getIndex())));

    constraint->constant = -cone.upperBound.constant;
    constraint->add(std::make_shared<ExpressionSquareRoot>(std::make_shared<ExpressionSum>(squares)));

    return (constraint);
}

NumericConstraintPtr TaskReformulateProblem::copyConstraintWithUserSpecifiedConvexity(const NumericConstraintPtr& C)
{
    auto sourceQuadratic = std::dynamic_pointer_cast<QuadraticConstraint>(C);
    auto sourceNonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(C);

    auto constraint = std::make_shared<NonlinearConstraint>(C->name, C->valueLHS, C->valueRHS);
    constraint->properties.classification
        = (C->properties.hasNonlinearExpression || C->properties.hasMonomialTerms || C->properties.hasSignomialTerms)
        ? E_ConstraintClassification::Nonlinear
        : E_ConstraintClassification::QuadraticConsideredAsNonlinear;
    constraint->ownerProblem = reformulatedProblem;

    copyLinearTermsToConstraint(sourceQuadratic->linearTerms, constraint);
    copyQuadraticTermsToConstraint(sourceQuadratic->quadraticTerms, constraint);

    if(sourceNonlinear)
    {
        copyMonomialTermsToConstraint(sourceNonlinear->monomialTerms, constraint);
        copySignomialTermsToConstraint(sourceNonlinear->signomialTerms, constraint);

        if(sourceNonlinear->nonlinearExpression)
            constraint->add(copyNonlinearExpression(sourceNonlinear->nonlinearExpression.get(), reformulatedProblem));
    }

    constraint->constant += C->constant;
    constraint->setFunctionConvexity(C->properties.userFunctionConvexity);

    return (constraint);
}

LinearTerms TaskReformulateProblem::partitionNonlinearSum(const std::shared_ptr<ExpressionSum>& source,
    bool reversedSigns, ES_PartitionNonlinearSums partitionQuadraticTermsStrategy, bool isObjective)
{
    LinearTerms resultLinearTerms;
    resultLinearTerms.takeOwnership(reformulatedProblem);

    if(source.get() == nullptr)
        return (resultLinearTerms);

    bool allNonlinearExpressionsReformulated = false;

    auto monomialFormulation = env->settings->getSetting<int>("Model.Reformulation.Monomials.Formulation");
    double varLowerBound = env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
    double varUpperBound = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");
    auto extractQuadraticTermsSetting
        = env->settings->getSetting<int>("Model.Reformulation.Quadratics.ExtractStrategy");
    auto quadraticStrategy = static_cast<ES_QuadraticProblemStrategy>(
        env->settings->getSetting<int>("Model.Reformulation.Quadratics.Strategy"));

    for(auto& T : source->children)
    {
        if(T->getType() == E_NonlinearExpressionTypes::Product) // Might be able to reuse auxiliary variable
                                                                // further if e.g. bilinear term
        {
            auto optionalQuadraticTerm
                = reformulateProductToQuadraticTerm(std::dynamic_pointer_cast<ExpressionProduct>(T));

            if(optionalQuadraticTerm) // The product was a quadratic term
            {
                QuadraticTerms quadTerms;
                quadTerms.takeOwnership(reformulatedProblem);
                quadTerms.add(optionalQuadraticTerm.value());

                auto [tmpLinearTerms, tmpQuadraticTerms, tmpConstant] = reformulateAndPartitionQuadraticSum(
                    quadTerms, reversedSigns, partitionQuadraticTermsStrategy, isObjective);

                // A constant from a fixed variable cannot be returned here, so the term is then partitioned as a
                // nonlinear term instead; the expressions have been simplified, so this should not happen
                if(tmpQuadraticTerms.size() == 0 && tmpConstant == 0.0)
                // Otherwise we cannot proceed and will continue as if nonbilinear term
                {
                    resultLinearTerms.add(tmpLinearTerms);
                    continue; // Continue to next nonlinear term
                }
            }

            auto optionalMonomialTerm
                = reformulateProductToMonomialTerm(std::dynamic_pointer_cast<ExpressionProduct>(T));

            if(optionalMonomialTerm && monomialFormulation != static_cast<int>(ES_ReformulationBinaryMonomials::None))
            // The product was a monomial term
            {
                MonomialTerms monomialTerms;
                monomialTerms.takeOwnership(reformulatedProblem);
                monomialTerms.add(optionalMonomialTerm.value());

                auto [tmpLinearTerms, tmpMonomialTerms] = reformulateMonomialSum(monomialTerms, reversedSigns);

                if(tmpMonomialTerms.size() == 0) // Otherwise we cannot proceed and will continue as if nonbilinear term
                {
                    resultLinearTerms.add(tmpLinearTerms);

                    continue; // Continue to next nonlinear term
                }
            }

            allNonlinearExpressionsReformulated = false;
        }

        if(!allNonlinearExpressionsReformulated)
        {
            // The auxiliary variable w >= f(x), or w >= -f(x) with the signs reversed, is shared by equal terms. A
            // constant factor of the term stays in f, since the auxiliary variable is otherwise scaled differently
            // from the term, which can make the cuts much less accurate in the objective function or constraint.
            const auto& expression = T;
            double sign = reversedSigns ? -1.0 : 1.0;
            auto key = std::make_pair(sign > 0.0, getStructuralKey(expression.get()));

            auto auxVariableIterator = nonlinearExpressionAuxVariables.find(key);

            if(auxVariableIterator != nonlinearExpressionAuxVariables.end())
            {
                resultLinearTerms.add(std::make_shared<LinearTerm>(1.0, auxVariableIterator->second));
                continue;
            }

            Interval bounds;

            try
            {
                bounds = getAuxiliaryVariableBounds(sign * expression->getBounds());
            }
            catch(IntervalError&)
            {
                bounds = Interval(varLowerBound, varUpperBound);
            }

            auto auxVariable = std::make_shared<AuxiliaryVariable>(
                "s_pnl_" + std::to_string(auxVariableCounter + 1), E_VariableType::Real, bounds.l(), bounds.u());
            auxVariable->properties.auxiliaryType = E_AuxiliaryVariableType::NonlinearExpressionPartitioning;
            auxVariableCounter++;
            env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::NonlinearExpressionPartitioning);

            nonlinearExpressionAuxVariables.emplace(key, auxVariable);

            resultLinearTerms.add(std::make_shared<LinearTerm>(1.0, auxVariable));

            bool extractQuadraticTerms = (extractQuadraticTermsSetting
                >= static_cast<int>(ES_QuadraticTermsExtractStrategy::ExtractTermsToSame));

            if(quadraticStrategy < ES_QuadraticProblemStrategy::ConvexQuadraticallyConstrained)
                extractQuadraticTerms = false;

            std::optional<QuadraticTermPtr> quadraticTerm;

            // If the extracted term is quadratic, create a quadratic constraint instead of a nonlinear one
            if(extractQuadraticTerms && expression->getType() == E_NonlinearExpressionTypes::Product
                && std::dynamic_pointer_cast<ExpressionProduct>(expression)->isQuadraticTerm())
            {
                quadraticTerm
                    = reformulateProductToQuadraticTerm(std::dynamic_pointer_cast<ExpressionProduct>(expression));
            }
            else if(extractQuadraticTerms && expression->getType() == E_NonlinearExpressionTypes::Square
                && std::dynamic_pointer_cast<ExpressionSquare>(expression)->child->getType()
                    == E_NonlinearExpressionTypes::Variable)
            {
                auto variable = std::dynamic_pointer_cast<ExpressionVariable>(
                    std::dynamic_pointer_cast<ExpressionSquare>(expression)->child);

                quadraticTerm = std::make_shared<QuadraticTerm>(1.0, variable->variable, variable->variable);
            }

            if(quadraticTerm)
            {
                // The variables of the term may belong to the original problem
                auto term = std::make_shared<QuadraticTerm>(sign * quadraticTerm.value()->coefficient,
                    reformulatedProblem->getVariable(quadraticTerm.value()->firstVariable->getIndex()),
                    reformulatedProblem->getVariable(quadraticTerm.value()->secondVariable->getIndex()));

                bool isSquare = (term->firstVariable == term->secondVariable);

                auto auxConstraint = std::make_shared<QuadraticConstraint>(
                    (isSquare ? "s_psnl_" : "s_pqnl_") + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
                auxConstraint->add(std::make_shared<LinearTerm>(-1.0, auxVariable));
                auxConstraintCounter++;

                auxConstraint->add(term);

                // The value of the auxiliary variable is the value of the term
                auxVariable->quadraticTerms.add(
                    std::make_shared<QuadraticTerm>(term->coefficient, term->firstVariable, term->secondVariable));

                reformulatedProblem->add(std::move(auxVariable));
                reformulatedProblem->add(std::move(auxConstraint));
            }
            else
            {
                auto auxConstraint = std::make_shared<NonlinearConstraint>(
                    "s_pnl_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
                auxConstraint->add(std::make_shared<LinearTerm>(-1.0, auxVariable));
                auxConstraintCounter++;

                if(sign < 0.0)
                {
                    auxConstraint->add(simplify(std::make_shared<ExpressionNegate>(
                        copyNonlinearExpression(expression.get(), reformulatedProblem))));
                }
                else
                {
                    auxConstraint->add(copyNonlinearExpression(expression.get(), reformulatedProblem));
                }

                auxVariable->nonlinearExpression = auxConstraint->nonlinearExpression;

                reformulatedProblem->add(std::move(auxVariable));
                reformulatedProblem->add(std::move(auxConstraint));
            }
        }
    }

    return (resultLinearTerms);
}

LinearTerms TaskReformulateProblem::partitionMonomialTerms(const MonomialTerms& sourceTerms, bool reversedSigns)
{
    LinearTerms resultLinearTerms;
    resultLinearTerms.takeOwnership(reformulatedProblem);

    if(sourceTerms.size() == 0)
        return (resultLinearTerms);

    double varLowerBound = env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
    double varUpperBound = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");

    // The terms are collected and added at once, since add(term) searches every term already added
    std::vector<LinearTermPtr> resultTerms;
    resultTerms.reserve(sourceTerms.size());

    for(auto& T : sourceTerms)
    {
        if(T->coefficient == 0.0)
            continue;

        double coefficient = std::abs(T->coefficient);

        // The auxiliary variable w >= sign * x1 * ... * xn with sign = +-1 is used as |c| * w, so that terms only
        // differing in their coefficient share the auxiliary variable, as for the signomial terms
        bool isPositive = ((T->coefficient < 0.0) == reversedSigns);

        std::vector<int> variableIndexes;

        for(auto& V : T->variables)
            variableIndexes.push_back(V->getIndex());

        std::sort(variableIndexes.begin(), variableIndexes.end());

        auto key = std::make_pair(isPositive, variableIndexes);
        auto auxVariableIterator = monomialAuxVariables.find(key);

        if(auxVariableIterator != monomialAuxVariables.end())
        {
            resultTerms.push_back(std::make_shared<LinearTerm>(coefficient, auxVariableIterator->second));
            continue;
        }

        Interval bounds;

        try
        {
            bounds = T->getBounds() / coefficient;

            if(reversedSigns)
                bounds = -1.0 * bounds;

            bounds = getAuxiliaryVariableBounds(bounds);
        }
        catch(IntervalError&)
        {
            bounds = Interval(varLowerBound, varUpperBound);
        }

        auto auxVariable = std::make_shared<AuxiliaryVariable>(
            "s_pmon_" + std::to_string(auxVariableCounter + 1), E_VariableType::Real, bounds.l(), bounds.u());
        auxVariable->properties.auxiliaryType = E_AuxiliaryVariableType::MonomialTermsPartitioning;
        auxVariableCounter++;
        env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::MonomialTermsPartitioning);

        monomialAuxVariables.emplace(key, auxVariable);

        resultTerms.push_back(std::make_shared<LinearTerm>(coefficient, auxVariable));

        auto auxConstraint = std::make_shared<NonlinearConstraint>(
            "s_pmon_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
        auxConstraint->add(std::make_shared<LinearTerm>(-1.0, auxVariable));
        auxConstraintCounter++;

        auto monomialTerm = std::make_shared<MonomialTerm>(T.get(), reformulatedProblem);
        monomialTerm->coefficient = isPositive ? 1.0 : -1.0;

        auxConstraint->add(monomialTerm);

        auxVariable->monomialTerms.push_back(monomialTerm);

        reformulatedProblem->add(std::move(auxVariable));
        reformulatedProblem->add(std::move(auxConstraint));
    }

    resultLinearTerms.add(LinearTerms(std::move(resultTerms)));

    return (resultLinearTerms);
}

LinearTerms TaskReformulateProblem::partitionSignomialTerms(const SignomialTerms& sourceTerms, bool reversedSigns)
{
    LinearTerms resultLinearTerms;
    resultLinearTerms.takeOwnership(reformulatedProblem);

    if(sourceTerms.size() == 0)
        return (resultLinearTerms);

    double varLowerBound = env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
    double varUpperBound = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");

    // The terms are collected and added at once, since add(term) searches every term already added
    std::vector<LinearTermPtr> resultTerms;
    resultTerms.reserve(sourceTerms.size());

    for(auto& T : sourceTerms)
    {
        if(T->coefficient == 0.0)
            continue;

        Interval bounds;

        double coefficient = std::abs(T->coefficient);

        // The auxiliary variable w >= sign * x1^p1 * ... * xn^pn with sign = +-1 is used as |c| * w, so that terms
        // only differing in their coefficient share the auxiliary variable
        bool isPositive = ((T->coefficient < 0.0) == reversedSigns);
        std::vector<std::pair<int, double>> elements;

        for(auto& E : T->elements)
            elements.emplace_back(E->variable->getIndex(), E->power);

        std::sort(elements.begin(), elements.end());

        auto key = std::make_pair(isPositive, elements);
        auto auxVariableIterator = signomialAuxVariables.find(key);

        if(auxVariableIterator != signomialAuxVariables.end())
        {
            resultTerms.push_back(std::make_shared<LinearTerm>(coefficient, auxVariableIterator->second));
            continue;
        }

        try
        {
            bounds = T->getBounds() / coefficient;

            if(reversedSigns)
                bounds = -1.0 * bounds;

            bounds = getAuxiliaryVariableBounds(bounds);
        }
        catch(IntervalError&)
        {
            bounds = Interval(varLowerBound, varUpperBound);
        }

        auto auxVariable = std::make_shared<AuxiliaryVariable>(
            "s_psig_" + std::to_string(auxVariableCounter + 1), E_VariableType::Real, bounds.l(), bounds.u());
        auxVariable->properties.auxiliaryType = E_AuxiliaryVariableType::SignomialTermsPartitioning;
        auxVariableCounter++;
        env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::SignomialTermsPartitioning);

        signomialAuxVariables.emplace(key, auxVariable);

        resultTerms.push_back(std::make_shared<LinearTerm>(coefficient, auxVariable));

        auto auxConstraint = std::make_shared<NonlinearConstraint>(
            "cs_psig_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
        auxConstraint->add(std::make_shared<LinearTerm>(-1.0, auxVariable));
        auxConstraintCounter++;

        auto signomialTerm = std::make_shared<SignomialTerm>(T.get(), reformulatedProblem);
        signomialTerm->coefficient /= coefficient;

        if(reversedSigns)
        {
            signomialTerm->coefficient *= -1.0;
        }

        auxConstraint->add(signomialTerm);

        auxVariable->signomialTerms.push_back(signomialTerm);

        // The variable must be in the problem before its bounds can be set through the problem, which also updates
        // the stored bound vectors
        reformulatedProblem->add(auxVariable);

        // The sign of the term is only known from its coefficient if no variable can be negative, e.g., not for x^3
        bool hasNonnegativeVariables = std::all_of(signomialTerm->elements.begin(), signomialTerm->elements.end(),
            [](const SignomialElementPtr& E) { return (E->variable->lowerBound >= 0.0); });

        if(hasNonnegativeVariables && signomialTerm->coefficient < 0.0 && auxVariable->upperBound > 0.0)
            reformulatedProblem->setVariableUpperBound(auxVariable->getIndex(), 0.0);
        else if(hasNonnegativeVariables && signomialTerm->coefficient > 0.0 && auxVariable->lowerBound < 0.0)
            reformulatedProblem->setVariableLowerBound(auxVariable->getIndex(), 0.0);

        auto numericConstraints = reformulateConstraint(auxConstraint);

        for(auto& C : numericConstraints)
            reformulatedProblem->add(std::move(C));
    }

    resultLinearTerms.add(LinearTerms(std::move(resultTerms)));

    return (resultLinearTerms);
}

std::tuple<LinearTerms, QuadraticTerms, double> TaskReformulateProblem::reformulateAndPartitionQuadraticSum(
    QuadraticTerms& sourceQuadraticTerms, bool reversedSigns, ES_PartitionNonlinearSums partitionStrategy,
    bool isObjective)
{
    LinearTerms resultLinearTerms;
    resultLinearTerms.takeOwnership(reformulatedProblem);
    QuadraticTerms resultQuadraticTerms;
    resultQuadraticTerms.takeOwnership(reformulatedProblem);
    double resultConstant = 0.0;

    // Terms with fixed variables are linear or constant, and should not get auxiliary variables. The source terms
    // belong to the original problem, so the remaining terms are copied instead of changed.
    auto isFixed = [this](const VariablePtr& variable)
    {
        auto reformulatedVariable = reformulatedProblem->getVariable(variable->getIndex());
        return (reformulatedVariable->lowerBound == reformulatedVariable->upperBound);
    };

    bool hasFixedVariables = std::any_of(sourceQuadraticTerms.begin(), sourceQuadraticTerms.end(),
        [&isFixed](const QuadraticTermPtr& T) { return (isFixed(T->firstVariable) || isFixed(T->secondVariable)); });

    QuadraticTerms reducedQuadraticTerms;

    if(hasFixedVariables)
    {
        // The linear terms and the constant returned are added as they are, so they must have their signs reversed
        double signfactor = reversedSigns ? -1.0 : 1.0;

        LinearTerms fixedLinearTerms;
        QuadraticTerms remainingTerms;

        for(auto& T : sourceQuadraticTerms)
        {
            auto firstVariable = reformulatedProblem->getVariable(T->firstVariable->getIndex());
            auto secondVariable = reformulatedProblem->getVariable(T->secondVariable->getIndex());

            bool firstVariableFixed = isFixed(firstVariable);
            bool secondVariableFixed = isFixed(secondVariable);

            if(firstVariableFixed && secondVariableFixed)
                resultConstant += signfactor * T->coefficient * firstVariable->lowerBound * secondVariable->lowerBound;
            else if(firstVariableFixed)
                fixedLinearTerms.push_back(std::make_shared<LinearTerm>(
                    signfactor * T->coefficient * firstVariable->lowerBound, secondVariable));
            else if(secondVariableFixed)
                fixedLinearTerms.push_back(std::make_shared<LinearTerm>(
                    signfactor * T->coefficient * secondVariable->lowerBound, firstVariable));
            else
                remainingTerms.push_back(
                    std::make_shared<QuadraticTerm>(T->coefficient, firstVariable, secondVariable));
        }

        // Merges duplicate terms, which only changes the copies
        QuadraticTerms mergedTerms;
        mergedTerms.add(remainingTerms);

        for(auto& T : mergedTerms)
        {
            if(T->coefficient != 0.0)
                reducedQuadraticTerms.push_back(T);
        }

        // Calculates the eigenvalues and properties of the remaining terms, used when choosing the reformulation
        reducedQuadraticTerms.takeOwnership(reformulatedProblem);
        reducedQuadraticTerms.getConvexity();

        resultLinearTerms.add(fixedLinearTerms);

        if(reducedQuadraticTerms.size() == 0)
            return std::tuple(resultLinearTerms, resultQuadraticTerms, resultConstant);
    }

    QuadraticTerms& quadraticTerms = hasFixedVariables ? reducedQuadraticTerms : sourceQuadraticTerms;

    // Native quadratic support also applies to the quadratic part of a higher-degree function. Keep it by
    // default, but honor an explicit partitioning setting from the options file or API.
    const auto partitionSetting = isObjective ? "Model.Reformulation.ObjectiveFunction.PartitionQuadraticTerms"
                                              : "Model.Reformulation.Constraint.PartitionQuadraticTerms";

    if(env->settings->getSettingPriority(partitionSetting) < E_SettingPriority::OptionsFile
        && !requiresIntegerBilinearReformulation(quadraticTerms))
    {
        bool canRetain = isObjective ? useNonconvexQuadraticObjective : useNonconvexQuadraticConstraints;
        bool canRetainConvex = isObjective ? useConvexQuadraticObjective : useConvexQuadraticConstraints;

        if(!canRetain && canRetainConvex)
        {
            auto convexity = quadraticTerms.getConvexity();
            bool hasConvexClassification = convexity == E_Convexity::Linear
                || convexity == (reversedSigns ? E_Convexity::Concave : E_Convexity::Convex);
            bool isConvex = reversedSigns ? quadraticTerms.maxEigenValue <= 0.0 : quadraticTerms.minEigenValue >= 0.0;
            bool isConvexWithinTolerance = reversedSigns ? quadraticTerms.maxEigenValueWithinTolerance
                                                         : quadraticTerms.minEigenValueWithinTolerance;
            // Obvious convex/nonconvex sums can be classified without computing their eigenvalue bounds.
            canRetain = hasConvexClassification
                && (isConvex
                    || (!isObjective && useConvexQuadraticConstraintsWithinTolerance && isConvexWithinTolerance));
        }

        if(canRetain)
            partitionStrategy = ES_PartitionNonlinearSums::Never;
    }

    bool performPartitioning = true;

    // The integer variables with artificial bounds, which are infinite here, should not prevent the partitioning
    auto hasLargeBounds = [&](const VariablePtr& variable)
    {
        return (
            (variable->upperBound > 1e15 || variable->lowerBound < -1e15) && !hasArtificialBound(variable->getIndex()));
    };

    if(partitionStrategy != ES_PartitionNonlinearSums::Always)
    {
        for(auto& T : quadraticTerms)
        {
            noteNonDiscretizedIntegerBilinearTerm(T->firstVariable, T->secondVariable);

            if(!T->isSquare && (hasLargeBounds(T->firstVariable) || hasLargeBounds(T->secondVariable)))
            {
                performPartitioning = false;
                break;
            }

            auto convexity = T->getConvexity();

            if((!reversedSigns && (convexity == E_Convexity::Convex))
                || (reversedSigns && (convexity == E_Convexity::Concave)))
            {
            }
            else if(T->isSquare && T->isBinary) // Square term b^2 -> b
            {
            }
            else if(T->isBilinear && T->isBinary) // Bilinear term b1*b2
            {
            }
            else if(T->isBilinear
                && (T->firstVariable->properties.type == E_VariableType::Binary
                    || T->secondVariable->properties.type == E_VariableType::Binary))
            // Bilinear term b1*x2 or x1*b2
            {
            }
            else if(useIntegerBilinearTermReformulation && T->isBilinear
                && (isDiscretizableInBilinearTerm(T->firstVariable)
                    || isDiscretizableInBilinearTerm(T->secondVariable)))
            // bilinear term i1*i2 or i1*x2
            {
            }
            else if(extractQuadraticTermsFromNonconvexExpressions) // Bilinear term +x1*x2 which will be extracted
                                                                   // to equality constraint
            {
            }
            else // Remaining nonconvex terms x1*x2 will remain as is
            {
                performPartitioning = false;
                break;
            }
        }
    }

    bool quadraticSumConvex = quadraticTerms.minEigenValueWithinTolerance;
    bool quadraticSumConcave = quadraticTerms.maxEigenValueWithinTolerance;

    bool allTermsConvex = quadraticTerms.checkAllForConvexityType(E_Convexity::Convex);
    bool allTermsConcave = quadraticTerms.checkAllForConvexityType(E_Convexity::Concave);

    auto quadraticDecompositionMethod = (ES_QuadraticDecomposition)env->settings->getSetting<int>(
        "Model.Reformulation.Quadratics.Decomposition.Method");

    // If the decomposition cannot be calculated, the terms are treated as without a decomposition.
    std::optional<LinearTerms> decomposedTerms;

    if(quadraticDecompositionMethod != ES_QuadraticDecomposition::None
        && partitionStrategy <= ES_PartitionNonlinearSums::IfConvex
        && (reversedSigns ? quadraticSumConcave : quadraticSumConvex)
        && !quadraticTerms.allSquares) // Use one of the quadratic decompositions
    {
        // The decompositions do not reverse the signs of the terms, so they are given terms with reversed signs
        QuadraticTerms negatedTerms;

        if(reversedSigns)
            negatedTerms = createNegatedQuadraticTerms(quadraticTerms);

        auto& termsToDecompose = reversedSigns ? negatedTerms : quadraticTerms;

        if(quadraticDecompositionMethod == ES_QuadraticDecomposition::EigenValueDecomposition)
            decomposedTerms = doEigenvalueDecomposition(termsToDecompose);
        else
            decomposedTerms = doLDLDecomposition(termsToDecompose);
    }

    if(decomposedTerms)
    {
        resultLinearTerms.add(*decomposedTerms);
    }
    else if(partitionStrategy == ES_PartitionNonlinearSums::Always
        || (!reversedSigns && allTermsConvex && partitionStrategy == ES_PartitionNonlinearSums::IfConvex)
        || (reversedSigns && allTermsConcave && partitionStrategy == ES_PartitionNonlinearSums::IfConvex)
        || (!reversedSigns && !quadraticSumConvex // should not reformulate if sum is convex unless forced
            && performPartitioning && partitionStrategy == ES_PartitionNonlinearSums::IfConvex)
        || (reversedSigns && !quadraticSumConcave // should not reformulate if sum is concave unless forced
            && performPartitioning && partitionStrategy == ES_PartitionNonlinearSums::IfConvex))
    {
        // The linear terms returned are added as they are, so they must have their signs reversed here
        double signfactor = reversedSigns ? -1.0 : 1.0;

        // The terms are collected and added at once, since add(term) searches every term already added
        std::vector<LinearTermPtr> resultTerms;
        resultTerms.reserve(quadraticTerms.size());

        // Terms that cannot be partitioned, e.g., x1*x2 with continuous variables when it is not extracted
        QuadraticTerms remainingTerms;

        for(auto& T : quadraticTerms)
        {
            auto firstVariable = reformulatedProblem->getVariable(T->firstVariable->getIndex());
            auto secondVariable = reformulatedProblem->getVariable(T->secondVariable->getIndex());

            noteNonDiscretizedIntegerBilinearTerm(firstVariable, secondVariable);

            if(T->isBilinear && !hasSafeBilinearLinearizationBounds(firstVariable, secondVariable))
            {
                remainingTerms.push_back(
                    std::make_shared<QuadraticTerm>(signfactor * T->coefficient, firstVariable, secondVariable));
                continue;
            }

            if(T->isSquare && T->isBinary) // Square term b^2 -> b
            {
                resultTerms.push_back(std::make_shared<LinearTerm>(signfactor * T->coefficient, firstVariable));
            }
            else if(T->isSquare && signfactor * T->coefficient > 0.0)
            {
                // The auxiliary variable w is only bounded from below, by x^2 <= w, so it can only replace a square
                // with a positive coefficient. With a negative coefficient, w could be increased to its upper bound
                // regardless of x, and the term would no longer restrict x.
                auto [auxVariable, newVariable]
                    = getSquareAuxiliaryVariable(firstVariable, 1.0, E_AuxiliaryVariableType::SquareTermsPartitioning);
                resultTerms.push_back(std::make_shared<LinearTerm>(signfactor * T->coefficient, auxVariable));
            }
            else if(T->isBilinear && T->isBinary) // Bilinear term b1*b2
            {
                auto [auxVariable, newVariable] = getBilinearAuxiliaryVariable(firstVariable, secondVariable);
                resultTerms.push_back(std::make_shared<LinearTerm>(signfactor * T->coefficient, auxVariable));
            }
            else if(T->isBilinear
                && (firstVariable->properties.type == E_VariableType::Binary
                    || secondVariable->properties.type == E_VariableType::Binary))
            // Bilinear term b1*x2 or x1*b2
            {
                auto [auxVariable, newVariable] = getBilinearAuxiliaryVariable(firstVariable, secondVariable);
                resultTerms.push_back(std::make_shared<LinearTerm>(signfactor * T->coefficient, auxVariable));
            }
            else if(useIntegerBilinearTermReformulation && T->isBilinear
                && (isDiscretizableInBilinearTerm(firstVariable) || isDiscretizableInBilinearTerm(secondVariable)))
            // bilinear term i1*i2 or i1*x2
            {
                auto [auxVariable, newVariable] = getBilinearAuxiliaryVariable(firstVariable, secondVariable);
                resultTerms.push_back(std::make_shared<LinearTerm>(signfactor * T->coefficient, auxVariable));
            }
            else if(extractQuadraticTermsFromNonconvexExpressions) // Bilinear term +x1*x2 which will be extracted
            // to equality constraint
            {
                auto [auxVariable, newVariable] = getBilinearAuxiliaryVariable(firstVariable, secondVariable);
                resultTerms.push_back(std::make_shared<LinearTerm>(signfactor * T->coefficient, auxVariable));
            }
            else // General bilinear term x1*x2 will remain as is, which only happens when partitioning is forced
            {
                remainingTerms.push_back(
                    std::make_shared<QuadraticTerm>(signfactor * T->coefficient, firstVariable, secondVariable));
            }
        }

        resultLinearTerms.add(LinearTerms(std::move(resultTerms)));

        if(remainingTerms.size() > 0)
            resultQuadraticTerms.add(remainingTerms);
    }
    else
    {
        // The terms are added all at once, since adding them one by one takes quadratic time in the number of terms
        QuadraticTerms copiedTerms;
        copiedTerms.reserve(quadraticTerms.size());
        double signfactor = reversedSigns ? -1.0 : 1.0;

        for(auto& T : quadraticTerms)
        {
            auto firstVariable = reformulatedProblem->getVariable(T->firstVariable->getIndex());
            auto secondVariable = reformulatedProblem->getVariable(T->secondVariable->getIndex());

            copiedTerms.push_back(
                std::make_shared<QuadraticTerm>(signfactor * T->coefficient, firstVariable, secondVariable));
        }

        resultQuadraticTerms.add(copiedTerms);
    }

    return std::tuple(resultLinearTerms, resultQuadraticTerms, resultConstant);
}

std::tuple<LinearTerms, MonomialTerms> TaskReformulateProblem::reformulateMonomialSum(
    const MonomialTerms& monomialTerms, bool reversedSigns)
{
    LinearTerms resultLinearTerms;
    resultLinearTerms.takeOwnership(reformulatedProblem);
    MonomialTerms resultMonomialTerms;
    resultMonomialTerms.takeOwnership(reformulatedProblem);

    double signfactor = reversedSigns ? -1.0 : 1.0;
    auto monomialFormulation = env->settings->getSetting<int>("Model.Reformulation.Monomials.Formulation");

    // The terms are collected and added at once, since add(term) searches every term already added
    std::vector<LinearTermPtr> resultTerms;
    resultTerms.reserve(monomialTerms.size());

    // Large sums often contain many distinct binary products. Reserve once for such a sum, but do not
    // repeatedly rehash the table for the common case of many small sums in separate constraints.
    if(monomialFormulation != static_cast<int>(ES_ReformulationBinaryMonomials::None)
        && monomialTerms.size() > binaryMonomialAuxVariables.size())
    {
        size_t binaryCount = std::count_if(
            monomialTerms.begin(), monomialTerms.end(), [](const MonomialTermPtr& term) { return term->isBinary; });
        if(binaryCount > binaryMonomialAuxVariables.size())
            binaryMonomialAuxVariables.reserve(binaryMonomialAuxVariables.size() + binaryCount);
    }

    // The binary products are factored together, and the loop below only handles the other terms
    bool factorProducts = factorBinaryProducts
        && std::count_if(
               monomialTerms.begin(), monomialTerms.end(), [](const MonomialTermPtr& term) { return term->isBinary; })
            >= 2;

    if(factorProducts)
    {
        std::vector<BinaryProduct> products;
        products.reserve(monomialTerms.size());

        for(auto& T : monomialTerms)
        {
            if(!T->isBinary)
                continue;

            // A power of a binary is the binary
            std::vector<int> indexes;
            indexes.reserve(T->variables.size());

            for(auto& V : T->variables)
                indexes.push_back(V->getIndex());

            std::sort(indexes.begin(), indexes.end());
            indexes.erase(std::unique(indexes.begin(), indexes.end()), indexes.end());
            products.emplace_back(std::move(indexes), T->coefficient);
        }

        // The rows of the formulation Simple: two per product of degree n, with n + 1 nonzeros each
        size_t simpleSize = 0;
        std::set<std::vector<int>> simpleProducts;

        for(const auto& [indexes, coefficient] : products)
        {
            if(indexes.size() > 1 && binaryMonomialAuxVariables.count(indexes) == 0
                && simpleProducts.insert(indexes).second)
                simpleSize += 2 * (indexes.size() + 1);
        }

        auto [sumFactor, sum] = planBinaryProductFactoring(std::move(products));

        std::set<int> countedSums;
        std::set<std::pair<int, int>> countedProducts;
        std::set<std::vector<int>> countedMonomials;
        size_t factoredSize = getFactoredBinarySumSize(sum, countedSums, countedProducts, countedMonomials);

        // Factoring is only used if its rows are smaller
        factorProducts = factoredSize < simpleSize;

        if(factorProducts)
        {
            createFactoredBinarySum(sum);

            // Only sums with a removed factor have a constant
            assert(sum->constant == 0.0);

            for(const auto& [coefficient, variable] : sum->terms)
                resultTerms.push_back(std::make_shared<LinearTerm>(signfactor * sumFactor * coefficient, variable));
        }
    }

    for(auto& T : monomialTerms)
    {
        std::vector<int> binaryMonomialKey;

        if(T->isBinary && factorProducts)
            continue;

        if(T->isBinary)
        {
            binaryMonomialKey.reserve(T->variables.size());
            for(auto& V : T->variables)
                binaryMonomialKey.push_back(V->getIndex());

            std::sort(binaryMonomialKey.begin(), binaryMonomialKey.end());

            // The product of the same binaries already has an auxiliary variable, defined by equality constraints
            auto auxVariableIterator = binaryMonomialAuxVariables.find(binaryMonomialKey);

            if(auxVariableIterator != binaryMonomialAuxVariables.end()
                && monomialFormulation != static_cast<int>(ES_ReformulationBinaryMonomials::None))
            {
                resultTerms.push_back(
                    std::make_shared<LinearTerm>(signfactor * T->coefficient, auxVariableIterator->second));
                continue;
            }
        }

        if(T->isBinary && monomialFormulation == static_cast<int>(ES_ReformulationBinaryMonomials::Simple))
        {
            auto N = T->variables.size();
            bool hasRepeatedVariables
                = std::adjacent_find(binaryMonomialKey.begin(), binaryMonomialKey.end()) != binaryMonomialKey.end();

            auto auxConstraint1 = std::make_shared<LinearConstraint>(
                "s_mon1" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
            auxConstraintCounter++;

            auto auxConstraint2 = std::make_shared<LinearConstraint>(
                "s_mon2" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, N - 1.0);
            auxConstraintCounter++;

            auto auxbVar = std::make_shared<AuxiliaryVariable>(
                "s_monb" + std::to_string(auxVariableCounter + 1), E_VariableType::Binary, 0.0, 1.0);
            auxVariableCounter++;
            auxbVar->properties.auxiliaryType = E_AuxiliaryVariableType::BinaryMonomial;
            env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryMonomial);

            // The auxiliary variable is the product of the variables, the coefficient is in the linear term below
            auto auxMonomialTerm = std::make_shared<MonomialTerm>(T.get(), reformulatedProblem);
            auxMonomialTerm->coefficient = 1.0;
            auxbVar->monomialTerms.add(auxMonomialTerm);

            resultTerms.push_back(std::make_shared<LinearTerm>(signfactor * T->coefficient, auxbVar));
            binaryMonomialAuxVariables.emplace(binaryMonomialKey, auxbVar);

            auxConstraint1->linearTerms.reserve(N + 1);
            auxConstraint2->linearTerms.reserve(N + 1);
            auxConstraint1->add(std::make_shared<LinearTerm>(static_cast<double>(N), auxbVar));
            auxConstraint2->add(std::make_shared<LinearTerm>(-1.0, auxbVar));

            // The variables of the term belong to the original problem
            for(auto& V : T->variables)
            {
                auto variable = reformulatedProblem->getVariable(V->getIndex());
                auto negativeTerm = std::make_shared<LinearTerm>(-1.0, variable);
                auto positiveTerm = std::make_shared<LinearTerm>(1.0, variable);

                // The usual case has one copy of each binary variable. Then the terms are already
                // distinct and the per-term search in add() is unnecessary. Keep add() for powers
                // such as b*b, where repeated variables must be merged.
                if(hasRepeatedVariables)
                {
                    auxConstraint1->add(negativeTerm);
                    auxConstraint2->add(positiveTerm);
                }
                else
                {
                    auxConstraint1->linearTerms.push_back(negativeTerm);
                    auxConstraint2->linearTerms.push_back(positiveTerm);
                }
            }

            reformulatedProblem->add(std::move(auxbVar));
            reformulatedProblem->add(std::move(auxConstraint1));
            reformulatedProblem->add(std::move(auxConstraint2));
        }
        else if(T->isBinary && monomialFormulation == static_cast<int>(ES_ReformulationBinaryMonomials::CostaLiberti))
        {
            int k = static_cast<int>(T->variables.size());

            AuxiliaryVariables lambdas;

            auto auxLambdaSum
                = std::make_shared<LinearConstraint>("s_monlam" + std::to_string(auxConstraintCounter), 1.0, 1.0);
            auxConstraintCounter++;

            auto numLambdas = std::pow(2, k);
            int numLambdasInt = static_cast<int>(numLambdas);

            // One weight for each vertex of the hypercube spanned by the variables
            for(auto i = 1; i <= numLambdasInt; i++)
            {
                auto auxLambda = std::make_shared<AuxiliaryVariable>(
                    "s_monlam" + std::to_string(auxVariableCounter + 1), E_VariableType::Real, 0.0, 1.0);
                auxLambda->properties.auxiliaryType = E_AuxiliaryVariableType::BinaryMonomial;

                // At a binary point, the weight of the vertex is one if the point is the vertex and zero otherwise,
                // i.e., the product of b_j for the variables at their upper bound and (1 - b_j) for the others
                auto vertexWeight = std::make_shared<ExpressionProduct>();

                for(int j = 1; j <= k; j++)
                {
                    double d = std::fmod(std::floor((i - 1.0) / std::pow(2, k - j)), 2.0);
                    auto variable = std::make_shared<ExpressionVariable>(
                        reformulatedProblem->getVariable(T->variables.at(j - 1)->getIndex()));

                    if(d == 0.0)
                        vertexWeight->children.push_back(std::make_shared<ExpressionSum>(
                            std::make_shared<ExpressionConstant>(1.0), std::make_shared<ExpressionNegate>(variable)));
                    else
                        vertexWeight->children.push_back(variable);
                }

                auxLambda->nonlinearExpression = vertexWeight;

                auxLambdaSum->add(std::make_shared<LinearTerm>(1.0, auxLambda));
                lambdas.push_back(auxLambda);
                auxVariableCounter++;
            }

            reformulatedProblem->add(std::move(auxLambdaSum));

            auto auxwVar = std::make_shared<AuxiliaryVariable>(
                "s_monw" + std::to_string(auxVariableCounter + 1), E_VariableType::Real, SHOT_DBL_MIN, SHOT_DBL_MAX);
            auxVariableCounter++;
            auxwVar->properties.auxiliaryType = E_AuxiliaryVariableType::BinaryMonomial;
            env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryMonomial);

            // The auxiliary variable is the product of the variables, the coefficient is in the linear term below
            auto auxMonomialTerm = std::make_shared<MonomialTerm>(T.get(), reformulatedProblem);
            auxMonomialTerm->coefficient = 1.0;
            auxwVar->monomialTerms.add(auxMonomialTerm);

            auto auxwSum
                = std::make_shared<LinearConstraint>("s_monw" + std::to_string(auxConstraintCounter), 0.0, 0.0);
            auxConstraintCounter++;
            auxwSum->add(std::make_shared<LinearTerm>(-1.0, auxwVar));

            resultTerms.push_back(std::make_shared<LinearTerm>(signfactor * T->coefficient, auxwVar));
            binaryMonomialAuxVariables.emplace(binaryMonomialKey, auxwVar);

            for(auto i = 1; i <= numLambdasInt; i++)
            {
                double bProd = 1.0;

                for(int j = 1; j <= k; j++)
                {
                    double d = std::fmod(std::floor((i - 1.0) / std::pow(2, k - j)), 2.0);
                    auto variable = reformulatedProblem->getVariable(T->variables.at(j - 1)->getIndex());
                    double lowerBound = variable->lowerBound;
                    double upperBound = variable->upperBound;
                    bProd *= ((d == 0.0) ? lowerBound : upperBound);
                }

                if(bProd != 0.0)
                    auxwSum->add(std::make_shared<LinearTerm>(bProd, lambdas.at(i - 1)));
            }

            for(int j = 1; j <= k; j++)
            {
                auto auxxSum
                    = std::make_shared<LinearConstraint>("s_monx" + std::to_string(auxConstraintCounter), 0.0, 0.0);
                auxConstraintCounter++;

                for(auto i = 1; i <= std::pow(2, k); i++)
                {
                    double d = std::fmod(std::floor((i - 1.0) / std::pow(2, k - j)), 2.0);
                    auto variable = reformulatedProblem->getVariable(T->variables.at(j - 1)->getIndex());
                    double lowerBound = variable->lowerBound;
                    double upperBound = variable->upperBound;
                    double b = (d == 0.0) ? lowerBound : upperBound;

                    if(b != 0.0)
                        auxxSum->add(std::make_shared<LinearTerm>(b, lambdas.at(i - 1)));
                }

                auxxSum->add(std::make_shared<LinearTerm>(
                    -1.0, reformulatedProblem->getVariable(T->variables.at(j - 1)->getIndex())));

                reformulatedProblem->add(std::move(auxxSum));
            }

            for(auto& L : lambdas)
            {
                reformulatedProblem->add(std::move(L));
            }

            reformulatedProblem->add(std::move(auxwVar));
            reformulatedProblem->add(std::move(auxwSum));
        }
        else
        {
            resultMonomialTerms.add(T);
        }
    }

    resultLinearTerms.add(LinearTerms(std::move(resultTerms)));

    return std::tuple(resultLinearTerms, resultMonomialTerms);
}

std::pair<double, std::shared_ptr<TaskReformulateProblem::FactoredBinarySum>>
    TaskReformulateProblem::planBinaryProductFactoring(std::vector<BinaryProduct> products)
{
    // Equal products are merged, so that a sum has one key whatever the order of its terms
    std::sort(products.begin(), products.end());

    std::vector<BinaryProduct> mergedProducts;
    mergedProducts.reserve(products.size());

    for(auto& P : products)
    {
        if(!mergedProducts.empty() && mergedProducts.back().first == P.first)
            mergedProducts.back().second += P.second;
        else
            mergedProducts.push_back(std::move(P));
    }

    mergedProducts.erase(std::remove_if(mergedProducts.begin(), mergedProducts.end(),
                             [](const BinaryProduct& P) { return P.second == 0.0; }),
        mergedProducts.end());

    // A sum and its negation, e.g., in the two sides of a constraint, share the plan with a positive first coefficient
    double sign = (!mergedProducts.empty() && mergedProducts.front().second < 0.0) ? -1.0 : 1.0;

    if(sign < 0.0)
    {
        for(auto& P : mergedProducts)
            P.second = -P.second;
    }

    if(auto sumIterator = factoredBinarySums.find(mergedProducts); sumIterator != factoredBinarySums.end())
        return std::make_pair(sign, sumIterator->second);

    auto sum = std::make_shared<FactoredBinarySum>();
    sum->id = factoredBinarySumCounter++;
    factoredBinarySums.emplace(mergedProducts, sum);

    std::vector<BinaryProduct> remaining = std::move(mergedProducts);

    while(!remaining.empty())
    {
        std::vector<BinaryProduct> nonlinearProducts;
        nonlinearProducts.reserve(remaining.size());
        std::unordered_map<int, int> occurrences;

        for(auto& P : remaining)
        {
            if(P.first.empty())
            {
                sum->constant += P.second;
            }
            else if(P.first.size() == 1)
            {
                sum->binaries.emplace_back(P.first[0], P.second);
            }
            else
            {
                for(int index : P.first)
                    occurrences[index]++;

                nonlinearProducts.push_back(std::move(P));
            }
        }

        if(nonlinearProducts.empty())
            break;

        // The binary in most products, and the one with the smallest index of these, so that the result does not
        // depend on the order of the hash table
        int factorIndex = -1;
        int factorOccurrences = 0;

        for(const auto& [index, count] : occurrences)
        {
            if(count > factorOccurrences || (count == factorOccurrences && index < factorIndex))
            {
                factorIndex = index;
                factorOccurrences = count;
            }
        }

        // No binary is in two products: each product gets its own auxiliary variable
        if(factorOccurrences < 2)
        {
            for(auto& P : nonlinearProducts)
                sum->monomials.push_back(std::move(P));

            break;
        }

        std::vector<BinaryProduct> factoredProducts;
        remaining.clear();

        for(auto& P : nonlinearProducts)
        {
            auto position = std::find(P.first.begin(), P.first.end(), factorIndex);

            if(position == P.first.end())
            {
                remaining.push_back(std::move(P));
                continue;
            }

            P.first.erase(position);
            factoredProducts.push_back(std::move(P));
        }

        // The binary times a sum with terms of both signs is the binary times the positive part minus the binary
        // times the negative part: the bounds of each part are tighter than those of the whole sum
        std::vector<std::vector<BinaryProduct>> parts;

        if(std::any_of(
               factoredProducts.begin(), factoredProducts.end(), [](const BinaryProduct& P) { return P.second > 0.0; })
            && std::any_of(factoredProducts.begin(), factoredProducts.end(),
                [](const BinaryProduct& P) { return P.second < 0.0; }))
        {
            parts.resize(2);

            for(auto& P : factoredProducts)
                parts[P.second > 0.0 ? 0 : 1].push_back(std::move(P));
        }
        else
        {
            parts.push_back(std::move(factoredProducts));
        }

        for(auto& part : parts)
        {
            auto [factor, factoredSum] = planBinaryProductFactoring(std::move(part));

            // A constant, a binary or a single product times the binary is a binary or a product of binaries
            bool isConstant
                = factoredSum->binaries.empty() && factoredSum->monomials.empty() && factoredSum->products.empty();
            bool isSingleBinary = factoredSum->constant == 0.0 && factoredSum->binaries.size() == 1
                && factoredSum->monomials.empty() && factoredSum->products.empty();
            bool isSingleMonomial = factoredSum->constant == 0.0 && factoredSum->binaries.empty()
                && factoredSum->monomials.size() == 1 && factoredSum->products.empty();

            if(isConstant)
            {
                sum->binaries.emplace_back(factorIndex, factor * factoredSum->constant);
            }
            else if(isSingleBinary)
            {
                auto [index, coefficient] = factoredSum->binaries[0];
                sum->monomials.emplace_back(
                    std::vector<int> { std::min(factorIndex, index), std::max(factorIndex, index) },
                    factor * coefficient);
            }
            else if(isSingleMonomial)
            {
                auto indexes = factoredSum->monomials[0].first;
                indexes.insert(std::upper_bound(indexes.begin(), indexes.end(), factorIndex), factorIndex);
                sum->monomials.emplace_back(std::move(indexes), factor * factoredSum->monomials[0].second);
            }
            else
            {
                sum->products.emplace_back(factorIndex, factoredSum, factor);
            }
        }
    }

    return std::make_pair(sign, sum);
}

size_t TaskReformulateProblem::getFactoredBinarySumSize(const std::shared_ptr<FactoredBinarySum>& sum,
    std::set<int>& countedSums, std::set<std::pair<int, int>>& countedProducts,
    std::set<std::vector<int>>& countedMonomials)
{
    if(sum->isCreated || !countedSums.insert(sum->id).second)
        return 0;

    size_t size = 0;

    // Two rows with the binaries and the auxiliary variable
    for(const auto& [indexes, coefficient] : sum->monomials)
    {
        if(binaryMonomialAuxVariables.count(indexes) == 0 && countedMonomials.insert(indexes).second)
            size += 2 * (indexes.size() + 1);
    }

    // Two rows with the binary and the auxiliary variable, and two with the terms of the sum as well
    for(const auto& [index, factoredSum, factor] : sum->products)
    {
        auto key = std::make_pair(index, factoredSum->id);

        if(factoredBinaryProductAuxVariables.count(key) > 0 || !countedProducts.insert(key).second)
            continue;

        size_t terms = factoredSum->binaries.size() + factoredSum->monomials.size() + factoredSum->products.size();
        size += 4 + 2 * (terms + 2);
        size += getFactoredBinarySumSize(factoredSum, countedSums, countedProducts, countedMonomials);
    }

    return size;
}

void TaskReformulateProblem::createFactoredBinarySum(const std::shared_ptr<FactoredBinarySum>& sum)
{
    if(sum->isCreated)
        return;

    // The terms are collected by the variable, in the order in which they are added
    std::unordered_map<VariablePtr, size_t> termPositions;

    auto addTerm = [&](double coefficient, const VariablePtr& variable)
    {
        if(auto position = termPositions.find(variable); position != termPositions.end())
        {
            sum->terms[position->second].first += coefficient;
            return;
        }

        termPositions.emplace(variable, sum->terms.size());
        sum->terms.emplace_back(coefficient, variable);
    };

    for(const auto& [index, coefficient] : sum->binaries)
        addTerm(coefficient, reformulatedProblem->getVariable(index));

    for(const auto& [indexes, coefficient] : sum->monomials)
        addTerm(coefficient, getBinaryMonomialAuxiliaryVariable(indexes));

    for(const auto& [index, factoredSum, factor] : sum->products)
    {
        createFactoredBinarySum(factoredSum);
        addTerm(factor, getFactoredBinaryProduct(index, factoredSum));
    }

    sum->terms.erase(std::remove_if(sum->terms.begin(), sum->terms.end(), [](const auto& T) { return T.first == 0.0; }),
        sum->terms.end());

    sum->lowerBound = sum->constant;
    sum->upperBound = sum->constant;

    for(const auto& [coefficient, variable] : sum->terms)
    {
        double first = coefficient * variable->lowerBound;
        double second = coefficient * variable->upperBound;
        sum->lowerBound += std::min(first, second);
        sum->upperBound += std::max(first, second);
    }

    sum->isCreated = true;
}

AuxiliaryVariablePtr TaskReformulateProblem::getFactoredBinaryProduct(
    int binaryIndex, const std::shared_ptr<FactoredBinarySum>& sum)
{
    auto key = std::make_pair(binaryIndex, sum->id);

    if(auto auxIterator = factoredBinaryProductAuxVariables.find(key);
        auxIterator != factoredBinaryProductAuxVariables.end())
        return auxIterator->second;

    auto binary = reformulatedProblem->getVariable(binaryIndex);
    double lower = sum->lowerBound;
    double upper = sum->upperBound;

    // w = b * s, with s in [l, u]: w is zero if b is zero and s if b is one
    auto auxVariable = std::make_shared<AuxiliaryVariable>("s_monf" + std::to_string(auxVariableCounter + 1),
        E_VariableType::Real, std::min(0.0, lower), std::max(0.0, upper));
    auxVariableCounter++;
    auxVariable->properties.auxiliaryType = E_AuxiliaryVariableType::BinaryMonomialFactor;
    env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryMonomialFactor);

    // The value of w in a point is b * (c + sum of a * y)
    if(sum->constant != 0.0)
        auxVariable->linearTerms.add(std::make_shared<LinearTerm>(sum->constant, binary));

    for(const auto& [coefficient, variable] : sum->terms)
        auxVariable->quadraticTerms.add(std::make_shared<QuadraticTerm>(coefficient, binary, variable));

    // w <= u * b and w >= l * b
    auto upperConstraint
        = std::make_shared<LinearConstraint>("s_monf1_" + std::to_string(auxConstraintCounter++), SHOT_DBL_MIN, 0.0);
    upperConstraint->add(std::make_shared<LinearTerm>(1.0, auxVariable));
    upperConstraint->add(std::make_shared<LinearTerm>(-upper, binary));

    auto lowerConstraint
        = std::make_shared<LinearConstraint>("s_monf2_" + std::to_string(auxConstraintCounter++), SHOT_DBL_MIN, 0.0);
    lowerConstraint->add(std::make_shared<LinearTerm>(-1.0, auxVariable));
    lowerConstraint->add(std::make_shared<LinearTerm>(lower, binary));

    // w <= s - l * (1 - b) and w >= s - u * (1 - b), i.e., w - sum of a * y - l * b <= c - l and
    // w - sum of a * y - u * b >= c - u
    auto sumUpperConstraint = std::make_shared<LinearConstraint>(
        "s_monf3_" + std::to_string(auxConstraintCounter++), SHOT_DBL_MIN, sum->constant - lower);
    auto sumLowerConstraint = std::make_shared<LinearConstraint>(
        "s_monf4_" + std::to_string(auxConstraintCounter++), sum->constant - upper, SHOT_DBL_MAX);

    for(const auto& constraint : { sumUpperConstraint, sumLowerConstraint })
    {
        constraint->linearTerms.reserve(sum->terms.size() + 2);
        constraint->add(std::make_shared<LinearTerm>(1.0, auxVariable));

        for(const auto& [coefficient, variable] : sum->terms)
            constraint->linearTerms.push_back(std::make_shared<LinearTerm>(-coefficient, variable));
    }

    sumUpperConstraint->add(std::make_shared<LinearTerm>(-lower, binary));
    sumLowerConstraint->add(std::make_shared<LinearTerm>(-upper, binary));

    factoredBinaryProductAuxVariables.emplace(key, auxVariable);

    reformulatedProblem->add(auxVariable);
    reformulatedProblem->add(std::move(upperConstraint));
    reformulatedProblem->add(std::move(lowerConstraint));
    reformulatedProblem->add(std::move(sumUpperConstraint));
    reformulatedProblem->add(std::move(sumLowerConstraint));

    return auxVariable;
}

AuxiliaryVariablePtr TaskReformulateProblem::getBinaryMonomialAuxiliaryVariable(const std::vector<int>& indexes)
{
    if(auto auxIterator = binaryMonomialAuxVariables.find(indexes); auxIterator != binaryMonomialAuxVariables.end())
        return auxIterator->second;

    auto N = indexes.size();

    // N * w <= sum of b and sum of b - w <= N - 1
    auto auxConstraint1
        = std::make_shared<LinearConstraint>("s_mon1" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
    auxConstraintCounter++;

    auto auxConstraint2
        = std::make_shared<LinearConstraint>("s_mon2" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, N - 1.0);
    auxConstraintCounter++;

    auto auxVariable = std::make_shared<AuxiliaryVariable>(
        "s_monb" + std::to_string(auxVariableCounter + 1), E_VariableType::Binary, 0.0, 1.0);
    auxVariableCounter++;
    auxVariable->properties.auxiliaryType = E_AuxiliaryVariableType::BinaryMonomial;
    env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryMonomial);

    Variables variables;
    variables.reserve(N);

    auxConstraint1->linearTerms.reserve(N + 1);
    auxConstraint2->linearTerms.reserve(N + 1);
    auxConstraint1->add(std::make_shared<LinearTerm>(static_cast<double>(N), auxVariable));
    auxConstraint2->add(std::make_shared<LinearTerm>(-1.0, auxVariable));

    for(int index : indexes)
    {
        auto variable = reformulatedProblem->getVariable(index);
        variables.push_back(variable);
        auxConstraint1->linearTerms.push_back(std::make_shared<LinearTerm>(-1.0, variable));
        auxConstraint2->linearTerms.push_back(std::make_shared<LinearTerm>(1.0, variable));
    }

    auxVariable->monomialTerms.add(std::make_shared<MonomialTerm>(1.0, variables));
    binaryMonomialAuxVariables.emplace(indexes, auxVariable);

    reformulatedProblem->add(auxVariable);
    reformulatedProblem->add(std::move(auxConstraint1));
    reformulatedProblem->add(std::move(auxConstraint2));

    return auxVariable;
}

template <class T>
void TaskReformulateProblem::copyLinearTermsToConstraint(const LinearTerms& terms, T destination, bool reversedSigns)
{
    double signCoefficient = (reversedSigns) ? -1.0 : 1.0;
    auto linearConstraint = std::dynamic_pointer_cast<LinearConstraint>(destination);

    // The terms are added all at once, since adding them one by one searches the terms added so far for every term
    LinearTerms copiedLinearTerms;

    for(auto& LT : terms)
    {
        auto variable = reformulatedProblem->getVariable(LT->variable->getIndex());

        if(variable->lowerBound == variable->upperBound)
        {
            linearConstraint->constant += signCoefficient * LT->coefficient * variable->lowerBound;
        }
        else
        {
            copiedLinearTerms.push_back(std::make_shared<LinearTerm>(signCoefficient * LT->coefficient, variable));
        }
    }

    if(copiedLinearTerms.size() > 0)
        linearConstraint->add(copiedLinearTerms);
}

template <class T>
void TaskReformulateProblem::copyQuadraticTermsToConstraint(
    const QuadraticTerms& terms, T destination, bool reversedSigns)
{
    double signCoefficient = (reversedSigns) ? -1.0 : 1.0;
    auto linearConstraint = std::static_pointer_cast<LinearConstraint>(destination);
    auto quadraticConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(destination);

    // The terms are added all at once, since adding them one by one searches the terms added so far for every term
    LinearTerms copiedLinearTerms;
    QuadraticTerms copiedQuadraticTerms;

    for(auto& QT : terms)
    {
        VariablePtr firstVariable = reformulatedProblem->getVariable(QT->firstVariable->getIndex());
        VariablePtr secondVariable = reformulatedProblem->getVariable(QT->secondVariable->getIndex());

        bool firstVariableFixed = firstVariable->lowerBound == firstVariable->upperBound;
        bool secondVariableFixed = secondVariable->lowerBound == secondVariable->upperBound;

        if(firstVariableFixed && secondVariableFixed)
        {
            linearConstraint->constant
                += signCoefficient * QT->coefficient * firstVariable->lowerBound * secondVariable->lowerBound;
        }
        else if(firstVariableFixed)
        {
            copiedLinearTerms.push_back(std::make_shared<LinearTerm>(
                signCoefficient * QT->coefficient * firstVariable->lowerBound, secondVariable));
        }
        else if(secondVariableFixed)
        {
            copiedLinearTerms.push_back(std::make_shared<LinearTerm>(
                signCoefficient * QT->coefficient * secondVariable->lowerBound, firstVariable));
        }
        else
        {
            copiedQuadraticTerms.push_back(
                std::make_shared<QuadraticTerm>(signCoefficient * QT->coefficient, firstVariable, secondVariable));
        }
    }

    if(copiedLinearTerms.size() > 0)
        linearConstraint->add(copiedLinearTerms);

    if(copiedQuadraticTerms.size() > 0)
        quadraticConstraint->add(copiedQuadraticTerms);
}

template <class T>
void TaskReformulateProblem::copyMonomialTermsToConstraint(
    const MonomialTerms& terms, T destination, bool reversedSigns)
{
    double signCoefficient = (reversedSigns) ? -1.0 : 1.0;

    for(auto& MT : terms)
    {
        double coefficient = MT->coefficient;
        Variables variables;

        for(auto& V : MT->variables)
        {
            if(V->lowerBound == V->upperBound)
                coefficient *= V->lowerBound;
            else
                variables.push_back(reformulatedProblem->getVariable(V->getIndex()));
        }

        std::dynamic_pointer_cast<NonlinearConstraint>(destination)
            ->add(std::make_shared<MonomialTerm>(signCoefficient * coefficient, variables));
    }
}

template <class T>
void TaskReformulateProblem::copySignomialTermsToConstraint(
    const SignomialTerms& terms, T destination, bool reversedSigns)
{
    double signCoefficient = (reversedSigns) ? -1.0 : 1.0;

    for(auto& ST : terms)
    {
        double coefficient = ST->coefficient;
        SignomialElements elements;

        for(auto& E : ST->elements)
            if(E->variable->lowerBound == E->variable->upperBound)
                coefficient *= std::pow(E->variable->lowerBound, E->power);
            else
                elements.push_back(std::make_shared<SignomialElement>(
                    reformulatedProblem->getVariable(E->variable->getIndex()), E->power));

        std::dynamic_pointer_cast<NonlinearConstraint>(destination)
            ->add(std::make_shared<SignomialTerm>(signCoefficient * coefficient, elements));
    }
}

template <class T>
void TaskReformulateProblem::copyLinearTermsToObjectiveFunction(
    const LinearTerms& terms, T destination, bool reversedSigns)
{
    double signCoefficient = (reversedSigns) ? -1.0 : 1.0;
    auto linearObjective = std::dynamic_pointer_cast<LinearObjectiveFunction>(destination);

    // The terms are added all at once, since adding them one by one searches the terms added so far for every term
    LinearTerms copiedLinearTerms;

    for(auto& LT : terms)
    {
        auto variable = reformulatedProblem->getVariable(LT->variable->getIndex());

        if(variable->lowerBound == variable->upperBound)
        {
            linearObjective->constant += signCoefficient * LT->coefficient * variable->lowerBound;
        }
        else
        {
            copiedLinearTerms.push_back(std::make_shared<LinearTerm>(signCoefficient * LT->coefficient, variable));
        }
    }

    if(copiedLinearTerms.size() > 0)
        linearObjective->add(copiedLinearTerms);
}

template <class T>
void TaskReformulateProblem::copyQuadraticTermsToObjectiveFunction(
    const QuadraticTerms& terms, T destination, bool reversedSigns)
{
    double signCoefficient = (reversedSigns) ? -1.0 : 1.0;
    auto linearObjective = std::static_pointer_cast<LinearObjectiveFunction>(destination);
    auto quadraticObjective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(destination);

    // The terms are added all at once, since adding them one by one searches the terms added so far for every term
    LinearTerms copiedLinearTerms;
    QuadraticTerms copiedQuadraticTerms;

    for(auto& QT : terms)
    {
        VariablePtr firstVariable = reformulatedProblem->getVariable(QT->firstVariable->getIndex());
        VariablePtr secondVariable = reformulatedProblem->getVariable(QT->secondVariable->getIndex());

        bool firstVariableFixed = firstVariable->lowerBound == firstVariable->upperBound;
        bool secondVariableFixed = secondVariable->lowerBound == secondVariable->upperBound;

        if(firstVariableFixed && secondVariableFixed)
        {
            linearObjective->constant
                += signCoefficient * QT->coefficient * firstVariable->lowerBound * secondVariable->lowerBound;
        }
        else if(firstVariableFixed)
        {
            copiedLinearTerms.push_back(std::make_shared<LinearTerm>(
                signCoefficient * QT->coefficient * firstVariable->lowerBound, secondVariable));
        }
        else if(secondVariableFixed)
        {
            copiedLinearTerms.push_back(std::make_shared<LinearTerm>(
                signCoefficient * QT->coefficient * secondVariable->lowerBound, firstVariable));
        }
        else
        {
            copiedQuadraticTerms.push_back(
                std::make_shared<QuadraticTerm>(signCoefficient * QT->coefficient, firstVariable, secondVariable));
        }
    }

    if(copiedLinearTerms.size() > 0)
        linearObjective->add(copiedLinearTerms);

    if(copiedQuadraticTerms.size() > 0)
        quadraticObjective->add(copiedQuadraticTerms);
}

void TaskReformulateProblem::addDecompositionComponent(const LinearTerms& componentTerms, double value,
    E_AuxiliaryVariableType auxVariableType, const std::string& name, std::vector<LinearTermPtr>& resultTerms,
    std::shared_ptr<QuadraticTerms> squareTerms)
{
    auto quadraticDecompositionFormulation = (ES_QuadraticDecompositionFormulation)env->settings->getSetting<int>(
        "Model.Reformulation.Quadratics.Decomposition.Formulation");

    // The component is value * y^2 with y = a1 * x1 + ... + an * xn. With one variable, y^2 is a^2 * x^2, which
    // needs no variable for y and shares the auxiliary variable of x^2 with the other square terms of x
    if(componentTerms.size() == 1)
    {
        auto variable = componentTerms[0]->variable;
        double coefficient = value * componentTerms[0]->coefficient * componentTerms[0]->coefficient;

        if(variable->properties.type == E_VariableType::Binary) // b^2 = b
        {
            resultTerms.push_back(std::make_shared<LinearTerm>(0.5 * coefficient, variable));
        }
        else if(squareTerms)
        {
            squareTerms->push_back(std::make_shared<QuadraticTerm>(0.5 * coefficient, variable, variable));
        }
        else if(quadraticDecompositionFormulation == ES_QuadraticDecompositionFormulation::CoefficientReformulated)
        {
            auto [auxVariable, newVariable] = getSquareAuxiliaryVariable(variable, coefficient, auxVariableType);
            resultTerms.push_back(std::make_shared<LinearTerm>(0.5, auxVariable));
        }
        else
        {
            auto [auxVariable, newVariable] = getSquareAuxiliaryVariable(variable, 1.0, auxVariableType);
            resultTerms.push_back(std::make_shared<LinearTerm>(0.5 * coefficient, auxVariable));
        }

        return;
    }

    auto auxConstraint = std::make_shared<LinearConstraint>(name + std::to_string(auxConstraintCounter), 0, 0);
    auxConstraintCounter++;

    auxConstraint->add(componentTerms);

    auto bounds = auxConstraint->linearTerms.calculate(sourceProblem->getVariableBounds());

    auto auxQuadVariable = std::make_shared<AuxiliaryVariable>(
        name + "_" + std::to_string(auxVariableCounter), E_VariableType::Real, bounds.l(), bounds.u());
    auxVariableCounter++;
    auxQuadVariable->properties.auxiliaryType = auxVariableType;

    // The value of the auxiliary variable is the value of the linear terms, which are added at once since adding them
    // one at a time searches all the terms added before, e.g., for each of thousands of terms in a dense LDL column
    std::vector<LinearTermPtr> auxVariableTerms;
    auxVariableTerms.reserve(componentTerms.size());

    for(auto& T : componentTerms)
        auxVariableTerms.push_back(std::make_shared<LinearTerm>(T->coefficient, T->variable));

    auxQuadVariable->linearTerms.add(LinearTerms(std::move(auxVariableTerms)));

    reformulatedProblem->add(auxQuadVariable);

    if(squareTerms)
    {
        squareTerms->push_back(std::make_shared<QuadraticTerm>(0.5 * value, auxQuadVariable, auxQuadVariable));
    }
    else if(quadraticDecompositionFormulation == ES_QuadraticDecompositionFormulation::CoefficientReformulated)
    {
        auto [auxVariable, newVariable] = getSquareAuxiliaryVariable(auxQuadVariable, value, auxVariableType);
        resultTerms.push_back(std::make_shared<LinearTerm>(0.5, auxVariable));
    }
    else
    {
        auto [auxVariable, newVariable] = getSquareAuxiliaryVariable(auxQuadVariable, 1.0, auxVariableType);
        resultTerms.push_back(std::make_shared<LinearTerm>(0.5 * value, auxVariable));
    }

    auxConstraint->add(std::make_shared<LinearTerm>(-1.0, auxQuadVariable));
    reformulatedProblem->add(std::move(auxConstraint));
}

QuadraticTerms TaskReformulateProblem::createNegatedQuadraticTerms(const QuadraticTerms& quadraticTerms)
{
    QuadraticTerms negatedTerms;
    negatedTerms.reserve(quadraticTerms.size());

    for(auto& T : quadraticTerms)
        negatedTerms.push_back(std::make_shared<QuadraticTerm>(-T->coefficient, T->firstVariable, T->secondVariable));

    // The variables can belong to either the original or the reformulated problem, as those of the source terms
    if(negatedTerms.size() > 0)
        negatedTerms.takeOwnership(negatedTerms[0]->firstVariable->ownerProblem.lock());

    // Calculates the matrix that is decomposed
    negatedTerms.getConvexity();

    return (negatedTerms);
}

std::optional<LinearTerms> TaskReformulateProblem::doEigenvalueDecomposition(
    QuadraticTerms& quadraticTerms, std::shared_ptr<QuadraticTerms> squareTerms)
{
    ScopedTimer eigenDecompositionTimer(env->timing, "ProblemReformulationEigenDecomp");

    LinearTerms resultLinearTerms;
    resultLinearTerms.takeOwnership(reformulatedProblem);

    auto eigenValueTolerance
        = env->settings->getSetting<double>("Model.Reformulation.Quadratics.Decomposition.Tolerance");

    // The eigenvectors are dense, so the decomposition takes O(n^3) time and O(n^2) memory, e.g., 3.2 GB for 20000
    // variables
    if(quadraticTerms.variableMap.size() > maximumSizeForEigenvalueDecomposition)
    {
        env->output->outputWarning(
            fmt::format("        The eigenvalue decomposition of quadratic terms in {} variables is "
                        "not calculated, since there are more than {}.",
                quadraticTerms.variableMap.size(), maximumSizeForEigenvalueDecomposition));
        return (std::nullopt);
    }

    quadraticTerms.computeEigenvectors();

    // Without eigenvectors, the terms are reformulated as without a decomposition by the caller
    if(!quadraticTerms.eigenvectorsComputed)
    {
        env->output->outputWarning("        The eigenvalue decomposition of quadratic terms could not be calculated.");
        return (std::nullopt);
    }

    // The terms are collected and added at once, since add(term) searches every term already added
    std::vector<LinearTermPtr> resultTerms;
    resultTerms.reserve(quadraticTerms.variableMap.size());

    for(size_t i = 0; i < quadraticTerms.variableMap.size(); i++)
    {
        double eigenvalue = quadraticTerms.matrixData->eigenvalues[i];

        if(std::abs(eigenvalue) < eigenValueTolerance)
            continue;

        LinearTerms componentTerms;

        double coefficientTolerance
            = decompositionCoefficientTolerance * quadraticTerms.matrixData->eigenvectors.col(i).cwiseAbs().maxCoeff();

        // The variables of the terms belong to the original problem, so the ones of the reformulated problem
        // are looked up by their index
        for(auto [VAR, j] : quadraticTerms.variableMap)
        {
            if(std::abs(quadraticTerms.matrixData->eigenvectors(j, i)) > coefficientTolerance)
                componentTerms.push_back(std::make_shared<LinearTerm>(
                    quadraticTerms.matrixData->eigenvectors(j, i), reformulatedProblem->getVariable(VAR->getIndex())));
        }

        addDecompositionComponent(componentTerms, eigenvalue, E_AuxiliaryVariableType::EigenvalueDecomposition, "q_evd",
            resultTerms, squareTerms);
    }

    resultLinearTerms.add(LinearTerms(std::move(resultTerms)));

    return (resultLinearTerms);
}

std::optional<LinearTerms> TaskReformulateProblem::doLDLDecomposition(
    QuadraticTerms& quadraticTerms, std::shared_ptr<QuadraticTerms> squareTerms)
{
    ScopedTimer ldlTimer(env->timing, "ProblemReformulationLDLDecomp");

    LinearTerms resultLinearTerms;
    resultLinearTerms.takeOwnership(reformulatedProblem);

    quadraticTerms.performLDLFactorization(
        env->settings->getSetting<double>("Model.Reformulation.Quadratics.Decomposition.LDLMaximumFill"));

    // The decomposition was not successful, using the eigenvalue decomposition instead
    if(!quadraticTerms.LDLFactorizationSuccessful)
    {
        if(quadraticTerms.LDLFactorizationTooDense)
        {
            env->output->outputWarning(
                fmt::format("        The LDL decomposition of quadratic terms in {} variables is "
                            "not calculated, since L would have {} nonzeros.",
                    quadraticTerms.variableMap.size(), quadraticTerms.LDLFactorNonzeros));
        }

        // The eigenvalue decomposition has a timer of its own
        ldlTimer.stop();
        return (doEigenvalueDecomposition(quadraticTerms, squareTerms));
    }

    auto eigenValueTolerance
        = env->settings->getSetting<double>("Model.Reformulation.Quadratics.Decomposition.Tolerance");

    // The terms are collected and added at once, since add(term) searches every term already added
    std::vector<LinearTermPtr> resultTerms;
    resultTerms.reserve(quadraticTerms.variableMap.size());

    // The variables of the terms belong to the original problem, so the ones of the reformulated problem are looked up
    // by their index. The terms of a component are in the order of variableMap, as when all its variables were
    // looped over for each column of L, but only the nonzeros of the sparse L are now visited.
    std::vector<VariablePtr> rowVariables(quadraticTerms.variableMap.size());
    std::vector<int> rowOrder(quadraticTerms.variableMap.size());
    int order = 0;

    for(auto [VAR, j] : quadraticTerms.variableMap)
    {
        rowVariables[j] = reformulatedProblem->getVariable(VAR->getIndex());
        rowOrder[j] = order++;
    }

    for(size_t i = 0; i < quadraticTerms.variableMap.size(); i++)
    {
        double diagValue = quadraticTerms.LDLDiag[i];

        if(std::abs(diagValue) < eigenValueTolerance)
            continue;

        std::vector<std::pair<int, double>> column;
        double largestElement = 0.0;

        for(Eigen::SparseMatrix<double>::InnerIterator it(quadraticTerms.matrixData->LDLMatrixL, i); it; ++it)
            largestElement = std::max(largestElement, std::abs(it.value()));

        for(Eigen::SparseMatrix<double>::InnerIterator it(quadraticTerms.matrixData->LDLMatrixL, i); it; ++it)
        {
            if(std::abs(it.value()) > decompositionCoefficientTolerance * largestElement)
                column.emplace_back(static_cast<int>(it.row()), it.value());
        }

        std::sort(column.begin(), column.end(), [&rowOrder](const auto& first, const auto& second)
            { return (rowOrder[first.first] < rowOrder[second.first]); });

        LinearTerms componentTerms;

        for(auto& [j, value] : column)
            componentTerms.push_back(std::make_shared<LinearTerm>(value, rowVariables[j]));

        addDecompositionComponent(
            componentTerms, diagValue, E_AuxiliaryVariableType::LDLDecomposition, "q_ldl", resultTerms, squareTerms);
    }

    resultLinearTerms.add(LinearTerms(std::move(resultTerms)));

    return (resultLinearTerms);
}

NonlinearExpressionPtr TaskReformulateProblem::reformulateNonlinearExpression(NonlinearExpressionPtr source)
{
    switch(source->getType())
    {
    case E_NonlinearExpressionTypes::Constant:
    case E_NonlinearExpressionTypes::Variable:
        break;
        /*case E_NonlinearExpressionTypes::Negate:
            std::dynamic_pointer_cast<ExpressionNegate>(source)->child
                = reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionNegate>(source)->child);
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionNegate>(source)));
            break;
        case E_NonlinearExpressionTypes::Invert:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionInvert>(source)));
            break;
        case E_NonlinearExpressionTypes::SquareRoot:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionSquareRoot>(source)));
            break;
        case E_NonlinearExpressionTypes::Square:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionSquare>(source)));
            break;
        case E_NonlinearExpressionTypes::Log:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionLog>(source)));
            break;
        case E_NonlinearExpressionTypes::Exp:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionExp>(source)));
            break;
        case E_NonlinearExpressionTypes::Cos:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionCos>(source)));
            break;
        case E_NonlinearExpressionTypes::ArcCos:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionArcCos>(source)));
            break;
        case E_NonlinearExpressionTypes::Sin:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionSin>(source)));
            break;
        case E_NonlinearExpressionTypes::ArcSin:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionArcSin>(source)));
            break;
        case E_NonlinearExpressionTypes::Tan:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionTan>(source)));
            break;
        case E_NonlinearExpressionTypes::ArcTan:
            return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionArcTan>(source)));
            break;*/
    case E_NonlinearExpressionTypes::Negate:
        // The negation of a linear expression is linear, so its argument is not extracted
        std::dynamic_pointer_cast<ExpressionNegate>(source)->child
            = reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionNegate>(source)->child);
        break;
    case E_NonlinearExpressionTypes::Invert:
    case E_NonlinearExpressionTypes::SquareRoot:
    case E_NonlinearExpressionTypes::Log:
    case E_NonlinearExpressionTypes::Exp:
    case E_NonlinearExpressionTypes::Cos:
    case E_NonlinearExpressionTypes::ArcCos:
    case E_NonlinearExpressionTypes::Sin:
    case E_NonlinearExpressionTypes::ArcSin:
    case E_NonlinearExpressionTypes::Tan:
    case E_NonlinearExpressionTypes::ArcTan:
    case E_NonlinearExpressionTypes::ErrorFunction:
    case E_NonlinearExpressionTypes::Sinh:
    case E_NonlinearExpressionTypes::Cosh:
    case E_NonlinearExpressionTypes::Tanh:
    case E_NonlinearExpressionTypes::SignPower:
    {
        auto unary = std::dynamic_pointer_cast<ExpressionUnary>(source);
        bool allowExtraction = allowsArgumentExtraction(source, unary->child);
        unary->child = extractArgument(reformulateNonlinearExpression(unary->child), false, allowExtraction);
        break;
    }
    case E_NonlinearExpressionTypes::Square:
    {
        // The square (a^T x + b)^2 becomes w^2, which is a quadratic term, and is better approximated by the cuts
        auto square = std::dynamic_pointer_cast<ExpressionSquare>(source);
        bool allowExtraction = allowsArgumentExtraction(source, square->child);
        square->child = extractArgument(reformulateNonlinearExpression(square->child), false, allowExtraction);

        // Extract quadratics
        source = reformulateNonlinearExpression(square);
        break;
    }
    case E_NonlinearExpressionTypes::Abs:
        return (reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionAbs>(source)));
        break;
    case E_NonlinearExpressionTypes::Divide:
    {
        auto division = std::dynamic_pointer_cast<ExpressionDivide>(source);
        bool allowNumerator = allowsArgumentExtraction(source, division->firstChild);
        bool allowDivisor = allowsArgumentExtraction(source, division->secondChild);
        division->firstChild
            = extractArgument(reformulateNonlinearExpression(division->firstChild), true, allowNumerator);
        division->secondChild
            = extractArgument(reformulateNonlinearExpression(division->secondChild), false, allowDivisor);
        break;
    }
    case E_NonlinearExpressionTypes::Power:
    {
        auto power = std::dynamic_pointer_cast<ExpressionPower>(source);
        bool allowBase = allowsArgumentExtraction(source, power->firstChild);
        bool allowExponent = allowsArgumentExtraction(source, power->secondChild);
        power->firstChild = extractArgument(reformulateNonlinearExpression(power->firstChild), false, allowBase);
        power->secondChild = extractArgument(reformulateNonlinearExpression(power->secondChild), false, allowExponent);
        break;
    }
    case E_NonlinearExpressionTypes::Sum:
        for(auto& C : std::dynamic_pointer_cast<ExpressionSum>(source)->children)
            C = reformulateNonlinearExpression(C);
        break;
    case E_NonlinearExpressionTypes::Product:
        // Extract quadratics
        source = extractProductFactors(
            reformulateNonlinearExpression(std::dynamic_pointer_cast<ExpressionProduct>(source)));
        break;
    }

    return (source);
}

NonlinearExpressionPtr TaskReformulateProblem::extractProductFactors(NonlinearExpressionPtr source)
{
    if(argumentExtraction < ES_NonlinearArgumentExtraction::ArgumentsAndProductFactors
        || source->getType() != E_NonlinearExpressionTypes::Product)
        return (source);

    // A linear product, e.g., a constant times a sum, gives nothing to approximate
    if(auto degree = getPolynomialDegree(source.get()); degree && degree.value() <= 1)
        return (source);

    auto product = std::dynamic_pointer_cast<ExpressionProduct>(source);

    for(auto& C : product->children)
        C = extractArgument(C, true, allowsArgumentExtraction(source, C));

    return (simplify(product));
}

bool TaskReformulateProblem::allowsArgumentExtraction(
    const NonlinearExpressionPtr& expression, const NonlinearExpressionPtr& argument)
{
    if(argumentExtraction == ES_NonlinearArgumentExtraction::None)
        return (false);

    auto degree = getPolynomialDegree(argument.get());

    // Other arguments are not extracted, or replaced by a constant
    if(!degree || degree.value() == 0)
        return (true);

    if(degree.value() == 2 && !extractQuadraticArguments)
        return (false);

    // A linear argument keeps the convexity of a function of only this argument, e.g., exp(w) with w = x1 + x2, but
    // not if its variables are also in another operand, e.g., the concave x/(1 + x) would become x/w
    if(degree.value() == 1)
    {
        NonlinearExpressions otherOperands;

        switch(expression->getType())
        {
        case E_NonlinearExpressionTypes::Divide:
        {
            auto division = std::dynamic_pointer_cast<ExpressionDivide>(expression);
            otherOperands.add(division->firstChild == argument ? division->secondChild : division->firstChild);
            break;
        }
        case E_NonlinearExpressionTypes::Power:
        {
            auto power = std::dynamic_pointer_cast<ExpressionPower>(expression);
            otherOperands.add(power->firstChild == argument ? power->secondChild : power->firstChild);
            break;
        }
        case E_NonlinearExpressionTypes::Product:
            for(auto& C : std::dynamic_pointer_cast<ExpressionProduct>(expression)->children)
            {
                if(C != argument)
                    otherOperands.add(C);
            }

            break;
        default:
            break;
        }

        Variables argumentVariables;
        argument->appendNonlinearVariables(argumentVariables);

        Variables otherVariables;

        for(auto& C : otherOperands)
            C->appendNonlinearVariables(otherVariables);

        bool sharesVariables = std::any_of(argumentVariables.begin(), argumentVariables.end(), [&](const VariablePtr& V)
            { return (std::find(otherVariables.begin(), otherVariables.end(), V) != otherVariables.end()); });

        if(!sharesVariables)
            return (true);
    }

    // The equality constraint of a quadratic argument is nonconvex, e.g., the convex sqrt((x1 + x2)^2 + x3^2) would
    // become the concave sqrt(w)
    auto convexity = expression->getConvexity();

    return (convexity != E_Convexity::Linear && convexity != E_Convexity::Convex && convexity != E_Convexity::Concave);
}

NonlinearExpressionPtr TaskReformulateProblem::extractArgument(
    NonlinearExpressionPtr argument, bool isProductFactor, bool allowExtraction)
{
    if(!allowExtraction || argumentExtraction == ES_NonlinearArgumentExtraction::None
        || argument->getType() == E_NonlinearExpressionTypes::Constant
        || argument->getType() == E_NonlinearExpressionTypes::Variable)
        return (argument);

    if(isProductFactor && argumentExtraction < ES_NonlinearArgumentExtraction::ArgumentsAndProductFactors)
        return (argument);

    // The degree is found from the structure first, so that an argument that is not extracted is not expanded
    auto degree = getPolynomialDegree(argument.get());

    if(!degree || (degree.value() == 2 && !extractQuadraticArguments))
        return (argument);

    auto parts = getPolynomialParts(argument.get());

    if(!parts)
        return (argument);

    parts->removeZeros();

    bool isQuadratic = (parts->degree() == 2);

    if(parts->degree() == 0)
        return (std::make_shared<ExpressionConstant>(parts->constant));

    if(!isQuadratic && parts->linear.size() == 1)
    {
        auto& [index, coefficient] = *parts->linear.begin();

        if(parts->constant == 0.0 && coefficient == 1.0)
            return (std::make_shared<ExpressionVariable>(reformulatedProblem->getVariable(index)));

        if(argumentExtraction < ES_NonlinearArgumentExtraction::AllAffineArguments)
            return (argument);
    }

    // A variable with an artificial bound is unbounded in the problem. The bounds of w, also from bound tightening,
    // would come from its artificial bound, so that w would keep the variable there after its artificial bound is
    // removed when a solution is found at it.
    for(auto& [index, coefficient] : parts->linear)
    {
        if(hasArtificialBound(index))
            return (argument);
    }

    for(auto& [indexes, coefficient] : parts->quadratic)
    {
        if(hasArtificialBound(indexes.first) || hasArtificialBound(indexes.second))
            return (argument);
    }

    // Equal arguments share the auxiliary variable
    auto key = getPolynomialKey(parts.value());

    if(auto iterator = argumentAuxVariables.find(key); iterator != argumentAuxVariables.end())
        return (std::make_shared<ExpressionVariable>(iterator->second));

    Interval bounds;

    try
    {
        bounds = getAuxiliaryVariableBounds(argument->getBounds());
    }
    catch(IntervalError&)
    {
        bounds = Interval(env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound"),
            env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound"));
    }

    auto auxVariableType
        = isQuadratic ? E_AuxiliaryVariableType::QuadraticArgument : E_AuxiliaryVariableType::LinearArgument;

    auto auxVariable = std::make_shared<AuxiliaryVariable>(
        "s_arg_" + std::to_string(auxVariableCounter + 1), E_VariableType::Real, bounds.l(), bounds.u());
    auxVariable->properties.auxiliaryType = auxVariableType;
    auxVariableCounter++;
    env->results->increaseAuxiliaryVariableCounter(auxVariableType);

    // The value of the auxiliary variable is the value of the argument. The terms are unique, since they come from
    // maps, so they are appended without searching for existing terms.
    auxVariable->constant = parts->constant;
    auxVariable->linearTerms.reserve(parts->linear.size());
    auxVariable->quadraticTerms.reserve(parts->quadratic.size());

    for(auto& [index, coefficient] : parts->linear)
        auxVariable->linearTerms.push_back(
            std::make_shared<LinearTerm>(coefficient, reformulatedProblem->getVariable(index)));

    for(auto& [indexes, coefficient] : parts->quadratic)
        auxVariable->quadraticTerms.push_back(std::make_shared<QuadraticTerm>(coefficient,
            reformulatedProblem->getVariable(indexes.first), reformulatedProblem->getVariable(indexes.second)));

    argumentAuxVariables.emplace(key, auxVariable);
    reformulatedProblem->add(auxVariable);

    // The equality constraint a^T x - w = -b, or q(x) - w = -b. Like the constraint of a bilinear term with nonconvex
    // quadratic constraints, it is added as it is and not reformulated further.
    std::string name = "s_arg_" + std::to_string(auxConstraintCounter);
    auxConstraintCounter++;

    double valueRHS = (parts->constant == 0.0) ? 0.0 : -parts->constant;

    // The constraint gets copies of the terms, which are added all at once
    LinearTerms constraintLinearTerms;
    constraintLinearTerms.reserve(auxVariable->linearTerms.size() + 1);

    for(auto& T : auxVariable->linearTerms)
        constraintLinearTerms.push_back(std::make_shared<LinearTerm>(T->coefficient, T->variable));

    constraintLinearTerms.push_back(std::make_shared<LinearTerm>(-1.0, auxVariable));

    if(isQuadratic)
    {
        QuadraticTerms constraintQuadraticTerms;
        constraintQuadraticTerms.reserve(auxVariable->quadraticTerms.size());

        for(auto& T : auxVariable->quadraticTerms)
            constraintQuadraticTerms.push_back(
                std::make_shared<QuadraticTerm>(T->coefficient, T->firstVariable, T->secondVariable));

        auto auxConstraint = std::make_shared<QuadraticConstraint>(name, valueRHS, valueRHS);
        auxConstraint->add(constraintLinearTerms);
        auxConstraint->add(constraintQuadraticTerms);
        reformulatedProblem->add(std::move(auxConstraint));
    }
    else
    {
        auto auxConstraint = std::make_shared<LinearConstraint>(name, valueRHS, valueRHS);
        auxConstraint->add(constraintLinearTerms);
        reformulatedProblem->add(std::move(auxConstraint));
    }

    return (std::make_shared<ExpressionVariable>(auxVariable));
}

NonlinearExpressionPtr TaskReformulateProblem::reformulateNonlinearExpression(std::shared_ptr<ExpressionAbs> source)
{
    auto [auxVariable, added] = getAbsoluteValueAuxiliaryVariable(source);

    if(!added) // Have already created the auxiliary constraints
        return (std::make_shared<ExpressionVariable>(auxVariable));

    // The bounds are calculated before the terms are extracted, since this removes them from the argument
    auto argumentBounds = getAuxiliaryVariableBounds(source->child->getBounds());

    auto [tmpLinearTerms, tmpQuadraticTerms, tmpMonomialTerms, tmpSignomialTerms, tmpNonlinearExpression, tmpConstant]
        = extractTermsAndConstant(source->child, true, true, true, true);

    // The remaining nonlinear part may contain other absolute values, which are replaced by their auxiliary variables;
    // the terms of the result are then extracted as well
    if(tmpNonlinearExpression)
    {
        auto [innerLinearTerms, innerQuadraticTerms, innerMonomialTerms, innerSignomialTerms, innerNonlinearExpression,
            innerConstant]
            = extractTermsAndConstant(reformulateNonlinearExpression(tmpNonlinearExpression), true, true, true, true);

        tmpLinearTerms.add(innerLinearTerms);
        tmpQuadraticTerms.add(innerQuadraticTerms);
        tmpMonomialTerms.add(innerMonomialTerms);
        tmpSignomialTerms.add(innerSignomialTerms);
        tmpNonlinearExpression = innerNonlinearExpression;
        tmpConstant += innerConstant;
    }

    AbsoluteValueDefinition definition;
    definition.variable = auxVariable;
    definition.linearTerms = tmpLinearTerms;
    definition.quadraticTerms = tmpQuadraticTerms;
    definition.monomialTerms = tmpMonomialTerms;
    definition.signomialTerms = tmpSignomialTerms;
    definition.nonlinearExpression = tmpNonlinearExpression;
    definition.constant = tmpConstant;
    definition.argumentBounds = argumentBounds;

    // The constraints f(x) - w <= 0 and -f(x) - w <= 0, i.e., w >= |f(x)|. An upper bound on w is added afterwards if
    // the optimum does not bound it, see addUpperBoundsOfAbsoluteValues()
    auto lowerSide1 = createAbsoluteValueConstraint(
        "s_cabs_" + std::to_string(auxConstraintCounter) + "_1", definition, 1.0, -1.0, nullptr, 0.0, 0.0);
    auxConstraintCounter++;

    auto lowerSide2 = createAbsoluteValueConstraint(
        "s_cabs_" + std::to_string(auxConstraintCounter) + "_2", definition, -1.0, -1.0, nullptr, 0.0, 0.0);
    auxConstraintCounter++;

    definition.definingConstraints = { lowerSide1, lowerSide2 };

    reformulatedProblem->add(lowerSide1);
    reformulatedProblem->add(lowerSide2);

    absoluteValueDefinitions.push_back(std::move(definition));

    return (std::make_shared<ExpressionVariable>(auxVariable));
}

NumericConstraintPtr TaskReformulateProblem::createAbsoluteValueConstraint(const std::string& name,
    const AbsoluteValueDefinition& definition, double argumentSign, double variableCoefficient,
    VariablePtr binaryVariable, double binaryCoefficient, double valueRHS)
{
    NumericConstraintPtr constraint;
    bool reversedSigns = (argumentSign < 0);

    if(definition.monomialTerms.size() > 0 || definition.signomialTerms.size() > 0 || definition.nonlinearExpression)
    {
        constraint = std::make_shared<NonlinearConstraint>(name, SHOT_DBL_MIN, valueRHS);
        constraint->properties.classification = E_ConstraintClassification::Nonlinear;
    }
    else if(definition.quadraticTerms.size() > 0)
    {
        // The quadratic terms are only given to the MIP solver as a quadratic constraint if it supports it
        QuadraticTerms signedTerms;

        for(auto& T : definition.quadraticTerms)
            signedTerms.add(
                std::make_shared<QuadraticTerm>(argumentSign * T->coefficient, T->firstVariable, T->secondVariable));

        bool isConvex = (signedTerms.getConvexity() <= E_Convexity::Convex);

        if(useNonconvexQuadraticConstraints || (useConvexQuadraticConstraints && isConvex))
        {
            constraint = std::make_shared<QuadraticConstraint>(name, SHOT_DBL_MIN, valueRHS);
            constraint->properties.classification = E_ConstraintClassification::Quadratic;
        }
        else
        {
            constraint = std::make_shared<NonlinearConstraint>(name, SHOT_DBL_MIN, valueRHS);
            constraint->properties.classification = E_ConstraintClassification::QuadraticConsideredAsNonlinear;
        }
    }
    else
    {
        constraint = std::make_shared<LinearConstraint>(name, SHOT_DBL_MIN, valueRHS);
        constraint->properties.classification = E_ConstraintClassification::Linear;
    }

    constraint->ownerProblem = reformulatedProblem;

    auto linearConstraint = std::dynamic_pointer_cast<LinearConstraint>(constraint);
    linearConstraint->constant = argumentSign * definition.constant;

    if(definition.linearTerms.size() > 0)
        copyLinearTermsToConstraint(definition.linearTerms, linearConstraint, reversedSigns);

    if(definition.quadraticTerms.size() > 0)
        copyQuadraticTermsToConstraint(
            definition.quadraticTerms, std::dynamic_pointer_cast<QuadraticConstraint>(constraint), reversedSigns);

    if(definition.monomialTerms.size() > 0)
        copyMonomialTermsToConstraint(
            definition.monomialTerms, std::dynamic_pointer_cast<NonlinearConstraint>(constraint), reversedSigns);

    if(definition.signomialTerms.size() > 0)
        copySignomialTermsToConstraint(
            definition.signomialTerms, std::dynamic_pointer_cast<NonlinearConstraint>(constraint), reversedSigns);

    if(definition.nonlinearExpression)
    {
        auto expression = copyNonlinearExpression(definition.nonlinearExpression.get(), reformulatedProblem);

        if(reversedSigns)
            std::dynamic_pointer_cast<NonlinearConstraint>(constraint)
                ->add(std::make_shared<ExpressionNegate>(expression));
        else
            std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->add(expression);
    }

    linearConstraint->add(std::make_shared<LinearTerm>(variableCoefficient, definition.variable));

    if(binaryVariable)
        linearConstraint->add(std::make_shared<LinearTerm>(binaryCoefficient, binaryVariable));

    return (constraint);
}

// The coefficient of a variable that occurs linearly in an expression, e.g., in the sums left in a nonlinear objective
// until the problem is finalized; zero if it does not occur and NaN if it occurs nonlinearly
static double getLinearCoefficientInExpression(const NonlinearExpressionPtr& expression, int index)
{
    switch(expression->getType())
    {
    case(E_NonlinearExpressionTypes::Constant):
        return (0.0);

    case(E_NonlinearExpressionTypes::Variable):
        return ((std::dynamic_pointer_cast<ExpressionVariable>(expression)->variable->getIndex() == index) ? 1.0 : 0.0);

    case(E_NonlinearExpressionTypes::Negate):
        return (
            -getLinearCoefficientInExpression(std::dynamic_pointer_cast<ExpressionNegate>(expression)->child, index));

    case(E_NonlinearExpressionTypes::Sum):
    {
        double coefficient = 0.0;

        for(auto& C : std::dynamic_pointer_cast<ExpressionSum>(expression)->children)
            coefficient += getLinearCoefficientInExpression(C, index);

        return (coefficient);
    }

    case(E_NonlinearExpressionTypes::Product):
    {
        // A product of constants and at most one factor that contains the variable
        double factor = 1.0;
        double coefficient = 0.0;
        int factorsWithVariable = 0;

        for(auto& C : std::dynamic_pointer_cast<ExpressionProduct>(expression)->children)
        {
            if(C->getType() == E_NonlinearExpressionTypes::Constant)
            {
                factor *= std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
                continue;
            }

            double childCoefficient = getLinearCoefficientInExpression(C, index);

            if(childCoefficient != 0.0)
            {
                coefficient = childCoefficient;
                factorsWithVariable++;
            }
            else
            {
                // A nonconstant factor that does not contain the variable may have any sign
                factor = std::numeric_limits<double>::quiet_NaN();
            }
        }

        if(factorsWithVariable == 0)
            return (0.0);

        return ((factorsWithVariable == 1) ? factor * coefficient : std::numeric_limits<double>::quiet_NaN());
    }

    default:
    {
        Variables variables;
        expression->appendNonlinearVariables(variables);

        for(auto& V : variables)
            if(V->getIndex() == index)
                return (std::numeric_limits<double>::quiet_NaN());

        return (0.0);
    }
    }
}

std::optional<double> TaskReformulateProblem::getLinearCoefficientOfVariable(
    const NumericConstraintPtr& constraint, int index)
{
    double coefficient = 0.0;
    bool found = false;

    if(auto linearConstraint = std::dynamic_pointer_cast<LinearConstraint>(constraint))
    {
        for(auto& T : linearConstraint->linearTerms)
        {
            if(T->variable->getIndex() == index)
            {
                coefficient += T->coefficient;
                found = true;
            }
        }
    }

    if(auto quadraticConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(constraint))
    {
        for(auto& T : quadraticConstraint->quadraticTerms)
        {
            if(T->firstVariable->getIndex() == index || T->secondVariable->getIndex() == index)
                return (std::numeric_limits<double>::quiet_NaN());
        }
    }

    if(auto nonlinearConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(constraint))
    {
        for(auto& T : nonlinearConstraint->monomialTerms)
            for(auto& V : T->variables)
                if(V->getIndex() == index)
                    return (std::numeric_limits<double>::quiet_NaN());

        for(auto& T : nonlinearConstraint->signomialTerms)
            for(auto& E : T->elements)
                if(E->variable->getIndex() == index)
                    return (std::numeric_limits<double>::quiet_NaN());

        if(nonlinearConstraint->nonlinearExpression)
        {
            double expressionCoefficient
                = getLinearCoefficientInExpression(nonlinearConstraint->nonlinearExpression, index);

            if(std::isnan(expressionCoefficient))
                return (expressionCoefficient);

            if(expressionCoefficient != 0.0)
            {
                coefficient += expressionCoefficient;
                found = true;
            }
        }
    }

    if(!found)
        return (std::nullopt);

    return (coefficient);
}

std::optional<double> TaskReformulateProblem::getLinearCoefficientOfVariableInObjective(int index)
{
    auto objective = reformulatedProblem->objectiveFunction;
    double coefficient = 0.0;
    bool found = false;

    if(auto linearObjective = std::dynamic_pointer_cast<LinearObjectiveFunction>(objective))
    {
        for(auto& T : linearObjective->linearTerms)
        {
            if(T->variable->getIndex() == index)
            {
                coefficient += T->coefficient;
                found = true;
            }
        }
    }

    if(auto quadraticObjective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective))
    {
        for(auto& T : quadraticObjective->quadraticTerms)
            if(T->firstVariable->getIndex() == index || T->secondVariable->getIndex() == index)
                return (std::numeric_limits<double>::quiet_NaN());
    }

    if(auto nonlinearObjective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective))
    {
        for(auto& T : nonlinearObjective->monomialTerms)
            for(auto& V : T->variables)
                if(V->getIndex() == index)
                    return (std::numeric_limits<double>::quiet_NaN());

        for(auto& T : nonlinearObjective->signomialTerms)
            for(auto& E : T->elements)
                if(E->variable->getIndex() == index)
                    return (std::numeric_limits<double>::quiet_NaN());

        if(nonlinearObjective->nonlinearExpression)
        {
            double expressionCoefficient
                = getLinearCoefficientInExpression(nonlinearObjective->nonlinearExpression, index);

            if(std::isnan(expressionCoefficient))
                return (expressionCoefficient);

            if(expressionCoefficient != 0.0)
            {
                coefficient += expressionCoefficient;
                found = true;
            }
        }
    }

    if(!found)
        return (std::nullopt);

    return (coefficient);
}

bool TaskReformulateProblem::isAbsoluteValueBoundedFromAbove(const AbsoluteValueDefinition& definition)
{
    // w >= |f| is exact if every occurrence of w prefers it smaller: a positive coefficient in a <= constraint, a
    // negative one in a >= constraint, or a positive one in a minimized objective. An occurrence in an equality or a
    // range, in a nonlinear term, or with the other sign, needs the upper bound w <= |f| as well.
    //
    // An occurrence in the argument f' = alpha w + ... of another absolute value W >= |f'|, e.g. in max(a, b, c) =
    // max(max(a, b), c), has w with both signs in the constraints defining W. It still prefers w smaller if W is
    // bounded from above itself and, wherever W occurs with a coefficient beta, w occurs with a coefficient gamma of
    // the same sign with |gamma| >= |beta alpha|: the sum gamma w + beta |alpha w + ...| is then monotone in w in the
    // direction that W is pushed. This holds with equality for the nested max and min.
    int index = definition.variable->getIndex();

    if(auto cached = absoluteValueBoundedFromAbove.find(index); cached != absoluteValueBoundedFromAbove.end())
        return (cached->second);

    // Absolute values in an argument are reformulated before the one they are in, so there are no cycles, but a
    // result is stored before the outer ones are checked in any case
    absoluteValueBoundedFromAbove[index] = false;

    auto isDefiningConstraint = [](const AbsoluteValueDefinition& D, const NumericConstraintPtr& C)
    {
        return (
            std::find(D.definingConstraints.begin(), D.definingConstraints.end(), C) != D.definingConstraints.end());
    };

    // The absolute values whose arguments contain w, with the coefficient of w in the argument
    std::vector<std::pair<const AbsoluteValueDefinition*, double>> outerAbsoluteValues;

    for(auto& C : reformulatedProblem->numericConstraints)
    {
        if(isDefiningConstraint(definition, C))
            continue;

        auto coefficient = getLinearCoefficientOfVariable(C, index);

        if(!coefficient || *coefficient == 0.0)
            continue;

        // An occurrence in a nonlinear term
        if(std::isnan(*coefficient))
            return (false);

        auto outer = std::find_if(absoluteValueDefinitions.begin(), absoluteValueDefinitions.end(),
            [&](const AbsoluteValueDefinition& D) { return (&D != &definition && isDefiningConstraint(D, C)); });

        if(outer != absoluteValueDefinitions.end())
        {
            if(std::none_of(outerAbsoluteValues.begin(), outerAbsoluteValues.end(),
                   [&](const auto& O) { return (O.first == &(*outer)); }))
                outerAbsoluteValues.emplace_back(&(*outer), std::abs(*coefficient));

            continue;
        }

        bool hasLowerSide = (C->valueLHS > SHOT_DBL_MIN);
        bool hasUpperSide = (C->valueRHS < SHOT_DBL_MAX);

        if(hasLowerSide && hasUpperSide)
            return (false);

        if(hasUpperSide && *coefficient < 0)
            return (false);

        if(hasLowerSide && *coefficient > 0)
            return (false);
    }

    // The properties of the objective are not updated until the problem is finalized
    bool isMinimize = (reformulatedProblem->objectiveFunction->direction == E_ObjectiveFunctionDirection::Minimize);

    if(auto coefficient = getLinearCoefficientOfVariableInObjective(index))
    {
        if(std::isnan(*coefficient) || (isMinimize && *coefficient < 0) || (!isMinimize && *coefficient > 0))
            return (false);
    }

    for(auto& [outer, alpha] : outerAbsoluteValues)
    {
        if(!isAbsoluteValueBoundedFromAbove(*outer))
            return (false);

        int outerIndex = outer->variable->getIndex();

        auto isMonotone = [outerAlpha = alpha](std::optional<double> beta, std::optional<double> gamma)
        {
            if(!beta || *beta == 0.0)
                return (true);

            double gammaValue = gamma.value_or(0.0);

            return (gammaValue * *beta > 0.0 && std::abs(gammaValue) >= (1.0 - 1e-9) * std::abs(*beta) * outerAlpha);
        };

        for(auto& C : reformulatedProblem->numericConstraints)
        {
            if(isDefiningConstraint(*outer, C))
                continue;

            if(!isMonotone(getLinearCoefficientOfVariable(C, outerIndex), getLinearCoefficientOfVariable(C, index)))
                return (false);
        }

        if(!isMonotone(
               getLinearCoefficientOfVariableInObjective(outerIndex), getLinearCoefficientOfVariableInObjective(index)))
            return (false);
    }

    absoluteValueBoundedFromAbove[index] = true;
    return (true);
}

void TaskReformulateProblem::addUpperBoundsOfAbsoluteValues()
{
    double maximumBigM = env->settings->getSetting<double>("Model.Reformulation.AbsoluteValue.MaximumBigM");
    absoluteValueBoundedFromAbove.clear();

    for(auto& D : absoluteValueDefinitions)
    {
        if(isAbsoluteValueBoundedFromAbove(D))
            continue;

        double lower = D.argumentBounds.l();
        double upper = D.argumentBounds.u();

        // |f| = f for a nonnegative argument and -f for a nonpositive one, so no binary is needed
        if(lower >= 0.0)
        {
            reformulatedProblem->add(createAbsoluteValueConstraint(
                "s_cabs_" + std::to_string(auxConstraintCounter++) + "_u", D, -1.0, 1.0, nullptr, 0.0, 0.0));
            continue;
        }

        if(upper <= 0.0)
        {
            reformulatedProblem->add(createAbsoluteValueConstraint(
                "s_cabs_" + std::to_string(auxConstraintCounter++) + "_u", D, 1.0, 1.0, nullptr, 0.0, 0.0));
            continue;
        }

        // The big-M values are the largest values of |f| - f and |f| + f
        double bigMNegative = -2.0 * lower;
        double bigMPositive = 2.0 * upper;

        if(bigMNegative > maximumBigM || bigMPositive > maximumBigM)
        {
            env->output->outputWarning(
                fmt::format("        The absolute value {} is only bounded from below, since the "
                            "bounds [{}, {}] of its argument give a too large big-M.",
                    D.variable->name, lower, upper));
            continue;
        }

        // The binary z is one if f >= 0, and then w <= f, and zero if f <= 0, and then w <= -f:
        // w - f + M1 z <= M1 and w + f - M2 z <= 0
        auto binary = std::make_shared<AuxiliaryVariable>(
            "s_absb_" + std::to_string(auxVariableCounter + 1), E_VariableType::Binary, 0.0, 1.0);
        binary->properties.auxiliaryType = E_AuxiliaryVariableType::AbsoluteValueSign;
        // The value of the binary in a point is calculated from f, the argument of |f| that defines w
        binary->nonlinearExpression = copyNonlinearExpression(
            std::dynamic_pointer_cast<ExpressionAbs>(D.variable->nonlinearExpression)->child.get(),
            reformulatedProblem);
        auxVariableCounter++;
        env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::AbsoluteValueSign);
        reformulatedProblem->add(binary);

        reformulatedProblem->add(
            createAbsoluteValueConstraint("s_cabs_" + std::to_string(auxConstraintCounter++) + "_u1", D, -1.0, 1.0,
                binary, bigMNegative, bigMNegative));
        reformulatedProblem->add(createAbsoluteValueConstraint(
            "s_cabs_" + std::to_string(auxConstraintCounter++) + "_u2", D, 1.0, 1.0, binary, -bigMPositive, 0.0));
    }
}

NonlinearExpressionPtr TaskReformulateProblem::reformulateNonlinearExpression(std::shared_ptr<ExpressionSquare> source)
{
    // Extract all quadratic terms from inside of the nonlinear expression
    auto convexity = source->getConvexity();

    if((extractQuadraticTermsFromNonconvexExpressions
           && (convexity > E_Convexity::Convex || convexity == E_Convexity::Unknown))
        || (extractQuadraticTermsFromConvexExpressions && convexity == E_Convexity::Convex))
    {
        auto [tmpLinearTerms, tmpQuadraticTerms, tmpMonomialTerms, tmpSignomialTerms, tmpNonlinearExpression,
            tmpConstant] = extractTermsAndConstant(source, false, false, true, false);

        if(tmpQuadraticTerms.size() > 0)
        {
            auto sum = std::make_shared<ExpressionSum>();

            for(auto& T : tmpQuadraticTerms)
            {
                if(!hasSafeBilinearLinearizationBounds(T->firstVariable, T->secondVariable))
                {
                    auto product = std::make_shared<ExpressionProduct>();
                    product->children = { std::make_shared<ExpressionConstant>(T->coefficient),
                        std::make_shared<ExpressionVariable>(
                            reformulatedProblem->getVariable(T->firstVariable->getIndex())),
                        std::make_shared<ExpressionVariable>(
                            reformulatedProblem->getVariable(T->secondVariable->getIndex())) };
                    sum->children.push_back(product);
                }
                else
                {
                    auto [auxVariable, newVariable] = getBilinearAuxiliaryVariable(T->firstVariable, T->secondVariable);
                    sum->children.push_back(std::make_shared<ExpressionVariable>(auxVariable));
                }
            }

            if(tmpNonlinearExpression)
                sum->children.push_back(reformulateNonlinearExpression(tmpNonlinearExpression));

            return (simplify(sum));
        }
    }

    source->child = reformulateNonlinearExpression(source->child);

    return (simplify(source));
}

NonlinearExpressionPtr TaskReformulateProblem::reformulateNonlinearExpression(std::shared_ptr<ExpressionProduct> source)
{
    // Extract all quadratic terms from inside of the nonlinear expression
    auto convexity = source->getConvexity();

    if((extractQuadraticTermsFromNonconvexExpressions
           && !(convexity > E_Convexity::Convex || convexity == E_Convexity::Unknown))
        || extractQuadraticTermsFromConvexExpressions)
    {
        auto [tmpLinearTerms, tmpQuadraticTerms, tmpMonomialTerms, tmpSignomialTerms, tmpNonlinearExpression,
            tmpConstant] = extractTermsAndConstant(source, false, false, true, false);

        if(tmpQuadraticTerms.size() > 0)
        {
            auto sum = std::make_shared<ExpressionSum>();

            for(auto& T : tmpQuadraticTerms)
            {
                if(!hasSafeBilinearLinearizationBounds(T->firstVariable, T->secondVariable))
                {
                    auto product = std::make_shared<ExpressionProduct>();
                    product->children = { std::make_shared<ExpressionConstant>(T->coefficient),
                        std::make_shared<ExpressionVariable>(
                            reformulatedProblem->getVariable(T->firstVariable->getIndex())),
                        std::make_shared<ExpressionVariable>(
                            reformulatedProblem->getVariable(T->secondVariable->getIndex())) };
                    sum->children.push_back(product);
                }
                else
                {
                    auto [auxVariable, newVariable] = getBilinearAuxiliaryVariable(T->firstVariable, T->secondVariable);
                    sum->children.push_back(std::make_shared<ExpressionVariable>(auxVariable));
                }
            }

            if(tmpNonlinearExpression)
                sum->children.push_back(reformulateNonlinearExpression(tmpNonlinearExpression));

            return (simplify(sum));
        }
    }

    for(auto& C : source->children)
        C = reformulateNonlinearExpression(C);

    return (simplify(source));
}

std::pair<AuxiliaryVariablePtr, bool> TaskReformulateProblem::getSquareAuxiliaryVariable(
    VariablePtr variable, double coefficient, E_AuxiliaryVariableType auxVariableType)
{
    auto auxVariableIterator = squareAuxVariables.find(std::make_pair(variable, coefficient));

    if(auxVariableIterator != squareAuxVariables.end())
        return (std::make_pair(auxVariableIterator->second, false));

    // Create a new variable

    // Get the max bounds

    double lowerBound = SHOT_DBL_MIN;
    double upperBound = SHOT_DBL_MAX;

    if(variable->lowerBound <= 0 && variable->upperBound >= 0)
    {
        lowerBound = std::min({ coefficient * variable->lowerBound * variable->lowerBound,
            coefficient * variable->upperBound * variable->upperBound, 0.0 });
        upperBound = std::max({ coefficient * variable->lowerBound * variable->lowerBound,
            coefficient * variable->upperBound * variable->upperBound, 0.0 });
    }
    else
    {
        lowerBound = std::min({ coefficient * variable->lowerBound * variable->lowerBound,
            coefficient * variable->upperBound * variable->upperBound });
        upperBound = std::max({ coefficient * variable->lowerBound * variable->lowerBound,
            coefficient * variable->upperBound * variable->upperBound });
    }

    E_VariableType variableType;

    if(variable->properties.type == E_VariableType::Binary && coefficient == 1.0)
    {
        variableType = E_VariableType::Binary;
    }
    else if(Utilities::isInteger(coefficient)
        && (variable->properties.type == E_VariableType::Binary || variable->properties.type == E_VariableType::Integer
            || variable->properties.type == E_VariableType::Semiinteger))
    {
        // The defining relation determines the auxiliary's value, so its integrality is redundant. Very large
        // integer columns have implicit solver limits even when given infinite bounds, so keep these real.
        variableType
            = (lowerBound <= -MIPSolverBase::largeAuxiliaryBound || upperBound >= MIPSolverBase::largeAuxiliaryBound)
            ? E_VariableType::Real
            : E_VariableType::Integer;
    }
    else
    {
        // The auxiliary variable is the square times the coefficient, so with a fractional coefficient, e.g., from a
        // decomposition, its value is not an integer
        variableType = E_VariableType::Real;
    }

    // A variable can have squares with different coefficients, e.g., from decompositions, which need unique names
    int numberOfSquares = squareAuxVariableCounts[variable->getIndex()]++;
    std::string name = "s_sq_" + variable->name + (numberOfSquares > 0 ? "_" + std::to_string(numberOfSquares) : "");

    auto auxVariable = std::make_shared<AuxiliaryVariable>(name, variableType, lowerBound, upperBound);

    auxVariableCounter++;
    auxVariable->properties.auxiliaryType = auxVariableType;
    env->results->increaseAuxiliaryVariableCounter(auxVariableType);

    reformulatedProblem->add((auxVariable));
    auxVariable->quadraticTerms.add(std::make_shared<QuadraticTerm>(coefficient, variable, variable));
    squareAuxVariables.emplace(std::make_pair(variable, coefficient), auxVariable);

    return (std::make_pair(auxVariable, true));
}

std::pair<AuxiliaryVariablePtr, bool> TaskReformulateProblem::getBilinearAuxiliaryVariable(
    VariablePtr firstVariable, VariablePtr secondVariable)
{
    // The variable with lower index is stored first in the key.
    int firstIndex = firstVariable->getIndex();
    int secondIndex = secondVariable->getIndex();
    auto key = std::make_pair(std::min(firstIndex, secondIndex), std::max(firstIndex, secondIndex));

    auto auxVariableIterator = bilinearAuxVariables.find(key);

    if(auxVariableIterator != bilinearAuxVariables.end())
        return (std::make_pair(auxVariableIterator->second, false));

    // Create a new variable

    // Get the max bounds
    auto valueList = { firstVariable->lowerBound * secondVariable->lowerBound,
        firstVariable->lowerBound * secondVariable->upperBound, firstVariable->upperBound * secondVariable->lowerBound,
        firstVariable->upperBound * secondVariable->upperBound };

    double lowerBound = std::min(valueList);
    double upperBound = std::max(valueList);

    E_VariableType variableType;
    E_AuxiliaryVariableType auxVariableType;

    if(firstVariable->properties.type == E_VariableType::Binary
        && secondVariable->properties.type == E_VariableType::Binary)
    {
        variableType = E_VariableType::Binary;
        auxVariableType = E_AuxiliaryVariableType::BinaryBilinear;
    }
    else if(firstVariable->properties.type == E_VariableType::Integer
        && secondVariable->properties.type == E_VariableType::Integer)
    {
        variableType = E_VariableType::Integer;
        auxVariableType = E_AuxiliaryVariableType::IntegerBilinear;
    }
    else if(firstVariable->properties.type == E_VariableType::Semiinteger
        && secondVariable->properties.type == E_VariableType::Semiinteger)
    {
        variableType = E_VariableType::Integer;
        auxVariableType = E_AuxiliaryVariableType::IntegerBilinear;
    }
    else if((firstVariable->properties.type == E_VariableType::Binary
                && (secondVariable->properties.type == E_VariableType::Integer
                    || secondVariable->properties.type == E_VariableType::Semiinteger))
        || ((firstVariable->properties.type == E_VariableType::Integer
                || firstVariable->properties.type == E_VariableType::Semiinteger)
            && secondVariable->properties.type == E_VariableType::Binary))
    {
        variableType = E_VariableType::Integer;
        auxVariableType = E_AuxiliaryVariableType::IntegerBilinear;
    }
    else
    {
        variableType = E_VariableType::Real;
        auxVariableType = E_AuxiliaryVariableType::ContinuousBilinear;
    }

    // As for a square, explicit integrality is unnecessary for the value of a product and can impose implicit limits
    // on a column whose bounds are too large for the solver's integer representation.
    if(variableType == E_VariableType::Integer
        && (lowerBound <= -MIPSolverBase::largeAuxiliaryBound || upperBound >= MIPSolverBase::largeAuxiliaryBound))
        variableType = E_VariableType::Real;

    auto auxVariable = std::make_shared<AuxiliaryVariable>(
        "s_bl_" + firstVariable->name + "_" + secondVariable->name, variableType, lowerBound, upperBound);
    auxVariableCounter++;
    auxVariable->properties.auxiliaryType = auxVariableType;
    env->results->increaseAuxiliaryVariableCounter(auxVariableType);

    reformulatedProblem->add((auxVariable));
    auxVariable->quadraticTerms.add(std::make_shared<QuadraticTerm>(1.0, firstVariable, secondVariable));
    bilinearAuxVariables.emplace(key, auxVariable);

    return (std::make_pair(auxVariable, true));
}

std::pair<AuxiliaryVariablePtr, bool> TaskReformulateProblem::getAbsoluteValueAuxiliaryVariable(
    std::shared_ptr<ExpressionAbs> source)
{
    auto key = getStructuralKey(source->child.get());

    auto auxVariableIterator = absoluteExpressionsAuxVariables.find(key);

    if(auxVariableIterator != absoluteExpressionsAuxVariables.end())
        return (std::make_pair(auxVariableIterator->second, false));

    // Create a new variable

    // Get the max bound
    auto bounds = getAuxiliaryVariableBounds(source->getBounds());

    auto auxVariable = std::make_shared<AuxiliaryVariable>(
        "s_abs_" + std::to_string(auxVariableCounter + 1), E_VariableType::Real, bounds.l(), bounds.u());
    auxVariable->properties.auxiliaryType = E_AuxiliaryVariableType::AbsoluteValue;
    auxVariableCounter++;
    env->results->increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType::AbsoluteValue);

    reformulatedProblem->add(auxVariable);
    // The value of w in a point is |f(x)|
    auxVariable->nonlinearExpression
        = std::make_shared<ExpressionAbs>(copyNonlinearExpression(source->child.get(), reformulatedProblem));

    absoluteExpressionsAuxVariables.emplace(key, auxVariable);

    return (std::make_pair(auxVariable, true));
}

void TaskReformulateProblem::createSquareReformulations()
{
    for(const auto& [PAIR, AUXVAR] : squareAuxVariables)
    {
        reformulateSquareTerm(PAIR.first, AUXVAR, PAIR.second);
        AUXVAR->properties.auxiliaryType = E_AuxiliaryVariableType::SquareTermsPartitioning;
    }
}

void TaskReformulateProblem::noteNonDiscretizedIntegerBilinearTerm(
    const VariablePtr& firstVariable, const VariablePtr& secondVariable)
{
    // Only terms that would be discretized if the domain limit allowed it
    if(!useIntegerBilinearTermReformulation || firstVariable == secondVariable)
        return;

    auto isType = [](const VariablePtr& V, E_VariableType type) { return (V->properties.type == type); };
    auto isInteger = [&](const VariablePtr& V)
    { return (isType(V, E_VariableType::Integer) || isType(V, E_VariableType::Semiinteger)); };

    if(isType(firstVariable, E_VariableType::Binary) || isType(secondVariable, E_VariableType::Binary)
        || (!isInteger(firstVariable) && !isInteger(secondVariable)))
        return;

    if(isDiscretizableInBilinearTerm(firstVariable) || isDiscretizableInBilinearTerm(secondVariable))
        return;

    nonDiscretizedIntegerBilinearTerms.emplace(std::min(firstVariable->getIndex(), secondVariable->getIndex()),
        std::max(firstVariable->getIndex(), secondVariable->getIndex()));
}

void TaskReformulateProblem::reportBilinearReformulations()
{
    if(!unsafeBilinearLinearizations.empty())
    {
        env->output->outputWarning(fmt::format(
            " {} bilinear terms could not be linearized: unsafe big-M values", unsafeBilinearLinearizations.size()));
    }

    if(nonDiscretizedIntegerBilinearTerms.size() > 0)
    {
        env->output->outputInfo(fmt::format(
            " {} integer bilinear terms not discretized: unbounded or domain over IntegerFormulation.MaxDomain "
            "= {}.",
            nonDiscretizedIntegerBilinearTerms.size(), maxBilinearIntegerReformulationDomain));
    }

    // The continuous formulation of a bilinear term, x * y = w, is nonconvex, which the assumption of convexity does
    // not hold for, so cuts of these constraints can cut off solutions
    if(env->settings->getSetting<bool>("Model.Convexity.AssumeConvex"))
    {
        if(auto numberOfTerms
            = reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::ContinuousBilinear).size();
            numberOfTerms > 0)
        {
            env->output->outputWarning(
                fmt::format(" {} bilinear terms have nonconvex reformulations despite AssumeConvex; the result may be "
                            "wrong.",
                    numberOfTerms));
        }
    }
}

bool TaskReformulateProblem::requiresIntegerBilinearReformulation(const QuadraticTerms& terms)
{
    if(env->settings->getSetting<int>("Model.Reformulation.Bilinear.IntegerFormulation")
        != static_cast<int>(ES_ReformulateBilinearInteger::Yes))
        return false;

    return std::any_of(terms.begin(), terms.end(),
        [this](const QuadraticTermPtr& term)
        {
            return term->isBilinear
                && (isDiscretizableInBilinearTerm(term->firstVariable)
                    || isDiscretizableInBilinearTerm(term->secondVariable));
        });
}

bool TaskReformulateProblem::hasArtificialBound(int variableIndex)
{
    // The variables of the reformulated problem do not have the flags for artificial bounds, but those of the source
    // problem have the same indexes. An auxiliary variable, e.g., of the epigraph, has no artificial bounds.
    if(variableIndex >= static_cast<int>(sourceProblem->allVariables.size()))
        return (false);

    auto& properties = sourceProblem->getVariable(variableIndex)->properties;
    return (properties.hasArtificialLowerBound || properties.hasArtificialUpperBound);
}

bool TaskReformulateProblem::isDiscretizableInBilinearTerm(const VariablePtr& variable)
{
    if(variable->properties.type != E_VariableType::Integer && variable->properties.type != E_VariableType::Semiinteger)
        return (false);

    if(variable->lowerBound <= SHOT_DBL_MIN || variable->upperBound >= SHOT_DBL_MAX)
        return (false);

    if(variable->upperBound - variable->lowerBound >= maxBilinearIntegerReformulationDomain)
        return (false);

    return (!hasArtificialBound(variable->getIndex()));
}

bool TaskReformulateProblem::hasSafeBilinearLinearizationBounds(
    const VariablePtr& firstVariable, const VariablePtr& secondVariable)
{
    if(firstVariable == secondVariable)
        return true;

    bool hasDiscreteFactor = firstVariable->properties.type == E_VariableType::Binary
        || secondVariable->properties.type == E_VariableType::Binary || isDiscretizableInBilinearTerm(firstVariable)
        || isDiscretizableInBilinearTerm(secondVariable);

    if(!hasDiscreteFactor)
        return true;

    double firstMagnitude = std::max(std::abs(firstVariable->lowerBound), std::abs(firstVariable->upperBound));
    double secondMagnitude = std::max(std::abs(secondVariable->lowerBound), std::abs(secondVariable->upperBound));
    double bigM = 2.0 * firstMagnitude * secondMagnitude;

    if(std::isfinite(bigM) && bigM < MIPSolverBase::largeAuxiliaryBound)
        return true;

    unsafeBilinearLinearizations.emplace(std::min(firstVariable->getIndex(), secondVariable->getIndex()),
        std::max(firstVariable->getIndex(), secondVariable->getIndex()));
    return false;
}

void TaskReformulateProblem::createBilinearReformulations()
{
    // Preserve the original index order of generated constraints despite hash-table lookup during construction.
    std::vector<std::pair<int, int>> keys;
    keys.reserve(bilinearAuxVariables.size());
    for(const auto& entry : bilinearAuxVariables)
        keys.push_back(entry.first);
    std::sort(keys.begin(), keys.end());

    for(const auto& key : keys)
    {
        auto AUXVAR = bilinearAuxVariables.at(key);
        auto firstVariable = reformulatedProblem->getVariable(key.first);
        auto firstVariableType = firstVariable->properties.type;

        auto secondVariable = reformulatedProblem->getVariable(key.second);
        auto secondVariableType = secondVariable->properties.type;

        if(firstVariableType == E_VariableType::Binary && secondVariableType == E_VariableType::Binary)
        {
            reformulateBinaryBilinearTerm(firstVariable, secondVariable, AUXVAR);
            AUXVAR->properties.auxiliaryType = E_AuxiliaryVariableType::BinaryBilinear;
        }
        else if((firstVariableType == E_VariableType::Binary && secondVariableType == E_VariableType::Real)
            || (firstVariableType == E_VariableType::Real && secondVariableType == E_VariableType::Binary))
        {
            reformulateBinaryContinuousBilinearTerm(firstVariable, secondVariable, AUXVAR);
            AUXVAR->properties.auxiliaryType = E_AuxiliaryVariableType::BinaryContinuousBilinear;
        }
        else if((firstVariableType == E_VariableType::Binary && secondVariableType == E_VariableType::Integer
                    && secondVariable->lowerBound > SHOT_DBL_MIN && secondVariable->upperBound < SHOT_DBL_MAX)
            || (firstVariableType == E_VariableType::Integer && secondVariableType == E_VariableType::Binary
                && firstVariable->lowerBound > SHOT_DBL_MIN && firstVariable->upperBound < SHOT_DBL_MAX))
        {
            // The binary variable is already a disjunction, so the integer variable does not need to be discretized
            reformulateBinaryContinuousBilinearTerm(firstVariable, secondVariable, AUXVAR);
            AUXVAR->properties.auxiliaryType = E_AuxiliaryVariableType::IntegerBilinear;
        }
        // Terms extracted from nonlinear expressions also get here, so the domain limit is checked again. The
        // discretization has one binary variable for each value of the integer variable. It is used regardless of
        // Model.Reformulation.Bilinear.IntegerFormulation, since the alternative for an extracted term is the
        // nonconvex continuous formulation below, not keeping the quadratic term.
        else if(isDiscretizableInBilinearTerm(firstVariable) || isDiscretizableInBilinearTerm(secondVariable))
        {
            reformulateIntegerBilinearTerm(firstVariable, secondVariable, AUXVAR);
            AUXVAR->properties.auxiliaryType = E_AuxiliaryVariableType::IntegerBilinear;
        }
        else if(firstVariableType == E_VariableType::Integer || firstVariableType == E_VariableType::Semiinteger
            || secondVariableType == E_VariableType::Integer || secondVariableType == E_VariableType::Semiinteger)
        {
            nonDiscretizedIntegerBilinearTerms.emplace(key);
            reformulateRealBilinearTerm(firstVariable, secondVariable, AUXVAR);
            AUXVAR->properties.auxiliaryType = E_AuxiliaryVariableType::ContinuousBilinear;
        }
        else if(firstVariableType == E_VariableType::Real && secondVariableType == E_VariableType::Real)
        {
            reformulateRealBilinearTerm(firstVariable, secondVariable, AUXVAR);
            AUXVAR->properties.auxiliaryType = E_AuxiliaryVariableType::ContinuousBilinear;
        }
        else
        {
        }
    }
}

void TaskReformulateProblem::reformulateBinaryBilinearTerm(
    VariablePtr firstVariable, VariablePtr secondVariable, AuxiliaryVariablePtr auxVariable)
{
    env->output->outputPhase("Reformulate product of binary variables");

    firstVariable = reformulatedProblem->getVariable(firstVariable->getIndex());
    secondVariable = reformulatedProblem->getVariable(secondVariable->getIndex());
    auto usedAuxVariable = reformulatedProblem->getVariable(auxVariable->getIndex());

    auto auxConstraint
        = std::make_shared<LinearConstraint>("s_binbl_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 1.0);
    auxConstraintCounter++;

    if(firstVariable == secondVariable)
    {
        auto linearTerm1 = std::make_shared<LinearTerm>(2.0, firstVariable);
        auto linearTerm2 = std::make_shared<LinearTerm>(-1.0, usedAuxVariable);

        auxConstraint->add(linearTerm1);
        auxConstraint->add(linearTerm2);
    }
    else
    {
        auto linearTerm1 = std::make_shared<LinearTerm>(1.0, firstVariable);
        auto linearTerm2 = std::make_shared<LinearTerm>(1.0, secondVariable);
        auto linearTerm3 = std::make_shared<LinearTerm>(-1.0, usedAuxVariable);

        auxConstraint->add(linearTerm1);
        auxConstraint->add(linearTerm2);
        auxConstraint->add(linearTerm3);
    }

    auto auxConstraintBound1
        = std::make_shared<LinearConstraint>("s_blbb_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
    auxConstraintBound1->add(std::make_shared<LinearTerm>(1.0, usedAuxVariable));
    auxConstraintBound1->add(std::make_shared<LinearTerm>(-1.0, firstVariable));
    auxConstraintCounter++;

    auto auxConstraintBound2
        = std::make_shared<LinearConstraint>("s_blbb_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
    auxConstraintBound2->add(std::make_shared<LinearTerm>(1.0, usedAuxVariable));
    auxConstraintBound2->add(std::make_shared<LinearTerm>(-1.0, secondVariable));
    auxConstraintCounter++;

    reformulatedProblem->add(std::move(auxConstraint));
    reformulatedProblem->add(std::move(auxConstraintBound1));
    reformulatedProblem->add(std::move(auxConstraintBound2));
}

void TaskReformulateProblem::reformulateBinaryContinuousBilinearTerm(
    VariablePtr firstVariable, VariablePtr secondVariable, AuxiliaryVariablePtr auxVariable)
{
    env->output->outputPhase("Reformulate product of binary and continuous variables");

    firstVariable = reformulatedProblem->getVariable(firstVariable->getIndex());
    secondVariable = reformulatedProblem->getVariable(secondVariable->getIndex());
    auto usedAuxVariable = reformulatedProblem->getVariable(auxVariable->getIndex());

    auto binaryVariable = (firstVariable->properties.type == E_VariableType::Binary) ? firstVariable : secondVariable;
    auto otherVariable = (firstVariable->properties.type == E_VariableType::Binary) ? secondVariable : firstVariable;

    // The product w = b * x of a binary variable b and a variable x with bounds L <= x <= U:
    // w >= x - U(1 - b)
    auto auxConstraint1 = std::make_shared<LinearConstraint>(
        "s_blbc_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, otherVariable->upperBound);
    auxConstraint1->add(std::make_shared<LinearTerm>(-1.0, usedAuxVariable));
    auxConstraint1->add(std::make_shared<LinearTerm>(1.0, otherVariable));
    if(otherVariable->upperBound != 0.0)
        auxConstraint1->add(std::make_shared<LinearTerm>(otherVariable->upperBound, binaryVariable));
    auxConstraintCounter++;

    // w <= x - L(1 - b)
    auto auxConstraint2 = std::make_shared<LinearConstraint>(
        "s_blbc_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, -otherVariable->lowerBound);
    auxConstraint2->add(std::make_shared<LinearTerm>(1.0, usedAuxVariable));
    auxConstraint2->add(std::make_shared<LinearTerm>(-1.0, otherVariable));
    if(otherVariable->lowerBound != 0.0)
        auxConstraint2->add(std::make_shared<LinearTerm>(-otherVariable->lowerBound, binaryVariable));
    auxConstraintCounter++;

    // w >= L b
    auto auxConstraint3
        = std::make_shared<LinearConstraint>("s_blbc_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0);
    auxConstraint3->add(std::make_shared<LinearTerm>(-1.0, usedAuxVariable));
    if(otherVariable->lowerBound != 0.0)
        auxConstraint3->add(std::make_shared<LinearTerm>(otherVariable->lowerBound, binaryVariable));
    auxConstraintCounter++;

    // w <= U b
    auto auxConstraint4
        = std::make_shared<LinearConstraint>("s_blbc_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0);
    auxConstraint4->add(std::make_shared<LinearTerm>(1.0, usedAuxVariable));
    if(otherVariable->upperBound != 0.0)
        auxConstraint4->add(std::make_shared<LinearTerm>(-otherVariable->upperBound, binaryVariable));
    auxConstraintCounter++;

    reformulatedProblem->add(std::move(auxConstraint1));
    reformulatedProblem->add(std::move(auxConstraint2));
    reformulatedProblem->add(std::move(auxConstraint3));
    reformulatedProblem->add(std::move(auxConstraint4));
}

void TaskReformulateProblem::reformulateIntegerBilinearTerm(
    VariablePtr firstVariable, VariablePtr secondVariable, AuxiliaryVariablePtr auxVariable)
{
    env->output->outputPhase("Reformulate product using integer discretization");

    firstVariable = reformulatedProblem->getVariable(firstVariable->getIndex());
    secondVariable = reformulatedProblem->getVariable(secondVariable->getIndex());
    auto usedAuxVariable = reformulatedProblem->getVariable(auxVariable->getIndex());

    VariablePtr discretizationVariable;
    VariablePtr nonDiscretizationVariable;
    Variables discretizationBinaries;

    bool foundFirstVariable = false;
    bool foundSecondVariable = false;
    bool firstVariableIsDiscrete = false;
    bool secondVariableIsDiscrete = false;

    if(firstVariable->properties.type == E_VariableType::Binary
        || firstVariable->properties.type == E_VariableType::Integer
        || firstVariable->properties.type == E_VariableType::Semiinteger)
    {
        foundFirstVariable
            = (integerAuxiliaryBinaryVariables.find(firstVariable) != integerAuxiliaryBinaryVariables.end());
        firstVariableIsDiscrete = true;
    }

    if(secondVariable->properties.type == E_VariableType::Binary
        || secondVariable->properties.type == E_VariableType::Integer
        || secondVariable->properties.type == E_VariableType::Semiinteger)
    {
        foundSecondVariable
            = (integerAuxiliaryBinaryVariables.find(secondVariable) != integerAuxiliaryBinaryVariables.end());
        secondVariableIsDiscrete = true;
    }

    bool firstVariableSmallerDomain = (firstVariable->upperBound - firstVariable->lowerBound
        < secondVariable->upperBound - secondVariable->lowerBound);

    if(foundFirstVariable && foundSecondVariable)
    {
        discretizationVariable = firstVariableSmallerDomain ? firstVariable : secondVariable;
        nonDiscretizationVariable = firstVariableSmallerDomain ? secondVariable : firstVariable;

        discretizationBinaries = integerAuxiliaryBinaryVariables[discretizationVariable];
    }
    else if(foundFirstVariable)
    {
        discretizationVariable = firstVariable;
        nonDiscretizationVariable = secondVariable;

        discretizationBinaries = integerAuxiliaryBinaryVariables[discretizationVariable];
    }
    else if(foundSecondVariable)
    {
        discretizationVariable = secondVariable;
        nonDiscretizationVariable = firstVariable;

        discretizationBinaries = integerAuxiliaryBinaryVariables[discretizationVariable];
    }
    else // Need to create binary variables and SOS1 constraint
    {
        // Only a discrete variable can be discretized, also when the other variable has a smaller domain
        if(firstVariableIsDiscrete && (firstVariableSmallerDomain || !secondVariableIsDiscrete))
        {
            discretizationVariable = firstVariable;
            nonDiscretizationVariable = secondVariable;
        }
        else
        {
            discretizationVariable = secondVariable;
            nonDiscretizationVariable = firstVariable;
        }

        auto auxFirstSum = std::make_shared<LinearConstraint>("s_bli" + std::to_string(auxConstraintCounter), 1.0, 1.0);
        auxConstraintCounter++;

        auto auxFirstSumVarDef
            = std::make_shared<LinearConstraint>("s_blx" + std::to_string(auxConstraintCounter), 0, 0);
        auxConstraintCounter++;

        auxFirstSumVarDef->add(std::make_shared<LinearTerm>(-1.0, discretizationVariable));

        for(auto i = discretizationVariable->lowerBound; i <= discretizationVariable->upperBound; i++)
        {
            auto auxBinary = std::make_shared<AuxiliaryVariable>(
                "s_bli" + std::to_string(auxVariableCounter + 1), E_VariableType::Binary, 0.0, 1.0);

            // Store only x - i. AuxiliaryVariable::calculate evaluates the corresponding one-hot weight.
            auxBinary->properties.auxiliaryType = E_AuxiliaryVariableType::IntegerDiscretization;
            auxBinary->constant = -i;
            auxBinary->linearTerms.add(std::make_shared<LinearTerm>(1.0, discretizationVariable));

            auxFirstSum->add(std::make_shared<LinearTerm>(1.0, auxBinary));
            auxFirstSumVarDef->add(std::make_shared<LinearTerm>(i, auxBinary));

            discretizationBinaries.push_back(auxBinary);
            reformulatedProblem->add(auxBinary);
            auxVariableCounter++;
        }

        reformulatedProblem->add(std::move(auxFirstSum));
        reformulatedProblem->add(std::move(auxFirstSumVarDef));

        integerAuxiliaryBinaryVariables.emplace(discretizationVariable, discretizationBinaries);
    }

    double M = 2 * std::max(std::abs(discretizationVariable->lowerBound), std::abs(discretizationVariable->upperBound))
        * std::max(std::abs(nonDiscretizationVariable->lowerBound), std::abs(nonDiscretizationVariable->upperBound));

    for(auto i = discretizationVariable->lowerBound; i <= discretizationVariable->upperBound; i++)
    {
        // The bounds of the discrete variable are integers, so the difference is exact
        auto binaryIndex = static_cast<std::size_t>(i - discretizationVariable->lowerBound);

        auto auxConstraint1
            = std::make_shared<LinearConstraint>("s_blw1_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, M);

        auto auxConstraint2
            = std::make_shared<LinearConstraint>("s_blw2_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, M);

        auxConstraintCounter++;

        auxConstraint1->add(std::make_shared<LinearTerm>(-1.0, usedAuxVariable));
        auxConstraint2->add(std::make_shared<LinearTerm>(1.0, usedAuxVariable));

        auxConstraint1->add(std::make_shared<LinearTerm>(i, nonDiscretizationVariable));
        auxConstraint2->add(std::make_shared<LinearTerm>(-i, nonDiscretizationVariable));

        auxConstraint1->add(std::make_shared<LinearTerm>(M, discretizationBinaries[binaryIndex]));

        auxConstraint2->add(std::make_shared<LinearTerm>(M, discretizationBinaries[binaryIndex]));

        reformulatedProblem->add(std::move(auxConstraint1));
        reformulatedProblem->add(std::move(auxConstraint2));
    }
}

void TaskReformulateProblem::reformulateSquareTerm(
    VariablePtr variable, AuxiliaryVariablePtr auxVariable, double coefficient)
{
    env->output->outputPhase("Reformulate square term");

    variable = reformulatedProblem->getVariable(variable->getIndex());
    auto usedAuxVariable = reformulatedProblem->getVariable(auxVariable->getIndex());

    if(useConvexQuadraticConstraints)
    {
        auto auxConstraint
            = std::make_shared<QuadraticConstraint>("s_sq_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
        auxConstraintCounter++;

        auxConstraint->add(std::make_shared<LinearTerm>(-1.0 / coefficient, usedAuxVariable));
        auxConstraint->add(std::make_shared<QuadraticTerm>(1.0, variable, variable));

        reformulatedProblem->add(std::move(auxConstraint));
    }
    else
    {
        auto auxConstraint
            = std::make_shared<NonlinearConstraint>("s_sq_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, 0.0);
        auxConstraintCounter++;

        auxConstraint->add(std::make_shared<LinearTerm>(-1.0 / coefficient, usedAuxVariable));
        auxConstraint->add(std::make_shared<QuadraticTerm>(1.0, variable, variable));

        reformulatedProblem->add(std::move(auxConstraint));
    }
}

void TaskReformulateProblem::reformulateRealBilinearTerm(
    VariablePtr firstVariable, VariablePtr secondVariable, AuxiliaryVariablePtr auxVariable)
{
    env->output->outputPhase("Reformulate product of continuous variables");

    firstVariable = reformulatedProblem->getVariable(firstVariable->getIndex());
    secondVariable = reformulatedProblem->getVariable(secondVariable->getIndex());
    auto usedAuxVariable = reformulatedProblem->getVariable(auxVariable->getIndex());

    bool isConvex = (firstVariable == secondVariable) ? true : false;

    std::string name = "s_blcc_" + std::to_string(auxConstraintCounter);
    auxConstraintCounter++;

    if(useNonconvexQuadraticConstraints)
    {
        // The equality constraint x * y - w = 0 is nonconvex, so it is only given to a MIP solver that supports
        // nonconvex quadratic constraints
        auto auxConstraint = std::make_shared<QuadraticConstraint>(name, 0.0, 0.0);

        auxConstraint->add(std::make_shared<LinearTerm>(-1.0, usedAuxVariable));
        auxConstraint->add(std::make_shared<QuadraticTerm>(1.0, firstVariable, secondVariable));

        reformulatedProblem->add(std::move(auxConstraint));
    }
    else
    {
        // The equality constraint is otherwise written as x * y - w <= 0 and -x * y + w <= 0. These constraints are
        // not reformulated further, since that would extract the bilinear term to a new auxiliary variable again.
        // The first constraint is convex for a square, so it can be given to a MIP solver that supports convex
        // quadratic constraints.
        if(useConvexQuadraticConstraints && isConvex)
        {
            auto upperSide = std::make_shared<QuadraticConstraint>(name, SHOT_DBL_MIN, 0.0);
            upperSide->add(std::make_shared<LinearTerm>(-1.0, usedAuxVariable));
            upperSide->add(std::make_shared<QuadraticTerm>(1.0, firstVariable, secondVariable));
            reformulatedProblem->add(std::move(upperSide));
        }
        else
        {
            auto upperSide = std::make_shared<NonlinearConstraint>(name, SHOT_DBL_MIN, 0.0);
            upperSide->add(std::make_shared<LinearTerm>(-1.0, usedAuxVariable));
            upperSide->add(std::make_shared<QuadraticTerm>(1.0, firstVariable, secondVariable));
            reformulatedProblem->add(std::move(upperSide));
        }

        auto lowerSide = std::make_shared<NonlinearConstraint>(name + "_rf", SHOT_DBL_MIN, 0.0);
        lowerSide->add(std::make_shared<LinearTerm>(1.0, usedAuxVariable));
        lowerSide->add(std::make_shared<QuadraticTerm>(-1.0, firstVariable, secondVariable));

        deferredConstraints.push_back(lowerSide);

        if(env->settings->getSetting<bool>("Model.Reformulation.Bilinear.AddConvexEnvelope"))
        {
            addBilinearMcCormickEnvelope(usedAuxVariable, firstVariable, secondVariable);
        }
    }
}

void TaskReformulateProblem::addBilinearMcCormickEnvelope(
    VariablePtr auxVariable, VariablePtr firstVariable, VariablePtr secondVariable)
{
    firstVariable = reformulatedProblem->getVariable(firstVariable->getIndex());
    secondVariable = reformulatedProblem->getVariable(secondVariable->getIndex());
    auto usedAuxVariable = reformulatedProblem->getVariable(auxVariable->getIndex());

    // The inequality sign * w >= sign * (b1 * y + b2 * x - b1 * b2) for w = x * y, where b1 is a bound of x and b2 of y
    auto addInequality = [&](double sign, double firstBound, double secondBound)
    {
        // There is no inequality for an infinite bound
        if(firstBound == SHOT_DBL_MIN || firstBound == SHOT_DBL_MAX || secondBound == SHOT_DBL_MIN
            || secondBound == SHOT_DBL_MAX)
            return;

        auto auxConstraint = std::make_shared<LinearConstraint>(
            "s_blmc_" + std::to_string(auxConstraintCounter), SHOT_DBL_MIN, sign * firstBound * secondBound);
        auxConstraint->add(std::make_shared<LinearTerm>(-sign, usedAuxVariable));
        auxConstraint->add(std::make_shared<LinearTerm>(sign * firstBound, secondVariable));
        auxConstraint->add(std::make_shared<LinearTerm>(sign * secondBound, firstVariable));
        auxConstraintCounter++;

        reformulatedProblem->add(std::move(auxConstraint));
    };

    addInequality(1.0, firstVariable->lowerBound, secondVariable->lowerBound);
    addInequality(1.0, firstVariable->upperBound, secondVariable->upperBound);
    addInequality(-1.0, firstVariable->upperBound, secondVariable->lowerBound);
    addInequality(-1.0, firstVariable->lowerBound, secondVariable->upperBound);
}

std::optional<QuadraticTermPtr> TaskReformulateProblem::reformulateProductToQuadraticTerm(
    std::shared_ptr<ExpressionProduct> product)
{
    auto optional = convertProductToQuadraticTerm(product);

    if(optional)
    {
        optional->get()->firstVariable = reformulatedProblem->getVariable(optional->get()->firstVariable->getIndex());
        optional->get()->secondVariable = reformulatedProblem->getVariable(optional->get()->secondVariable->getIndex());
        optional->get()->takeOwnership(reformulatedProblem);
    }

    return (optional);
}

std::optional<MonomialTermPtr> TaskReformulateProblem::reformulateProductToMonomialTerm(
    std::shared_ptr<ExpressionProduct> product)

{
    auto optional = convertProductToMonomialTerm(product);

    if(optional)
    {
        for(auto& VAR : optional->get()->variables)
            VAR = reformulatedProblem->getVariable(VAR->getIndex());

        optional->get()->takeOwnership(reformulatedProblem);
    }

    return (optional);
}

} // namespace SHOT
