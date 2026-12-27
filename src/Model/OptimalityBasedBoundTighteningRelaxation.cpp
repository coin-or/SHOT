/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "OptimalityBasedBoundTighteningRelaxation.h"

#include "Problem.h"

#include "../MIPSolver/IMIPSolver.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>

namespace SHOT
{

namespace
{
    // The envelopes are only built from bounds up to this size. Larger bounds, e.g., those derived by dividing by a
    // small lower bound of another variable, give envelope rows that LP solvers cannot solve accurately.
    constexpr double maximumEnvelopeBound = 1e6;

    // Envelope rows with a larger ratio between their coefficients, or a larger constant, are left out, and terms
    // whose contribution is at most minimumTermContribution over the bounds of their column are moved to the sides.
    // This keeps the relaxation valid.
    constexpr double maximumCoefficientRatio = 1e6;
    constexpr double maximumEnvelopeConstant = 1e12;
    constexpr double minimumTermContribution = 1e-6;

    // Bounds of auxiliary columns beyond this are given to the MIP solver as missing
    constexpr double maximumColumnBound = 1e12;

    constexpr double infinity = std::numeric_limits<double>::infinity();

    constexpr double pi = 3.14159265358979323846;

    // The most points where the derivative of a periodic function equals the slope of a row that are evaluated. A
    // larger domain only gets the bounds of the function.
    constexpr double maximumNumberOfCriticalPoints = 1000.0;

    // A point of a periodic function this close to the domain counts as inside it, e.g., a pole of tan
    constexpr double periodicPointTolerance = 1e-9;

    // Whether x0 + period*k is in [lower, upper] for an integer k
    bool hasPeriodicPoint(double x0, double period, double lower, double upper)
    {
        return (std::floor((upper + periodicPointTolerance - x0) / period)
            >= std::ceil((lower - periodicPointTolerance - x0) / period));
    }

    bool isFinite(double value) { return (value > SHOT_DBL_MIN && value < SHOT_DBL_MAX); }

    // The line from (-1, f(-1)) that touches f(x) = sign(x)*|x|^p, p > 1, does so at the point c in (0, 1) where
    // c^p + 1 = p*c^(p-1)*(c + 1), e.g., c = 1/2 for p = 3 (Liberti and Pantelides, 2003). Since f(k*x) = k^p*f(x), the
    // line from (L, f(L)) with L < 0 touches f at -c*L. The difference of the sides is positive at zero and negative at
    // one, and decreases in between, so the root is found by bisection.
    double getOddPowerTangentRatio(double power)
    {
        double low = 0.0;
        double high = 1.0;

        for(int k = 0; k < 100; k++)
        {
            double middle = 0.5 * (low + high);

            if(std::pow(middle, power) + 1.0 - power * std::pow(middle, power - 1.0) * (middle + 1.0) > 0.0)
                low = middle;
            else
                high = middle;
        }

        return (0.5 * (low + high));
    }

    // A bound too large for the envelopes is missing, in its own direction, e.g., a lower bound of 1e7 is not a bound
    // at infinity
    double getEnvelopeLowerBound(double bound)
    {
        return ((bound < -maximumEnvelopeBound || bound > maximumEnvelopeBound) ? SHOT_DBL_MIN : bound);
    }

    double getEnvelopeUpperBound(double bound)
    {
        return ((bound < -maximumEnvelopeBound || bound > maximumEnvelopeBound) ? SHOT_DBL_MAX : bound);
    }

    // A bound of an auxiliary column beyond maximumColumnBound is missing, in its own direction, e.g., a lower bound
    // that overflows to infinity is not a bound at infinity
    double getColumnLowerBound(double bound)
    {
        return (
            (std::isnan(bound) || bound < -maximumColumnBound || bound > maximumColumnBound) ? SHOT_DBL_MIN : bound);
    }

    double getColumnUpperBound(double bound)
    {
        return (
            (std::isnan(bound) || bound < -maximumColumnBound || bound > maximumColumnBound) ? SHOT_DBL_MAX : bound);
    }

    // SHOT's missing bounds as infinities, so that the functions can be evaluated at them
    double toInfinity(double bound)
    {
        if(bound <= SHOT_DBL_MIN)
            return (-infinity);

        if(bound >= SHOT_DBL_MAX)
            return (infinity);

        return (bound);
    }

    // A value that is not finite is a missing bound, in the direction of the bound
    double fromInfinity(double value, bool isLower)
    {
        if(std::isnan(value) || value <= SHOT_DBL_MIN || value >= SHOT_DBL_MAX)
            return (isLower ? SHOT_DBL_MIN : SHOT_DBL_MAX);

        return (value);
    }

    bool isInteger(double value) { return (std::isfinite(value) && std::floor(value) == value); }

    bool isEvenInteger(double value) { return (isInteger(value) && std::fmod(value, 2.0) == 0.0); }

    void hashCombine(size_t& seed, size_t value) { seed ^= value + 0x9e3779b97f4a7c15ULL + (seed << 6) + (seed >> 2); }

    size_t hashDouble(double value)
    {
        // Zeros of both signs are equal, so they must have the same hash
        if(value == 0.0)
            value = 0.0;

        std::uint64_t bits;
        std::memcpy(&bits, &value, sizeof(bits));
        return (std::hash<std::uint64_t>()(bits));
    }

    enum class Curvature
    {
        Convex,
        Concave,
        None
    };
} // namespace

void OptimalityBasedBoundTighteningRelaxation::LinearForm::normalize()
{
    std::sort(terms.begin(), terms.end(),
        [](const PairIndexValue& first, const PairIndexValue& second) { return (first.index < second.index); });

    std::vector<PairIndexValue> merged;
    merged.reserve(terms.size());

    for(auto& T : terms)
    {
        if(!merged.empty() && merged.back().index == T.index)
            merged.back().value += T.value;
        else
            merged.push_back(T);
    }

    merged.erase(std::remove_if(merged.begin(), merged.end(), [](const PairIndexValue& T) { return (T.value == 0.0); }),
        merged.end());

    terms = std::move(merged);

    if(constant == 0.0)
        constant = 0.0;
}

bool OptimalityBasedBoundTighteningRelaxation::LinearForm::operator==(const LinearForm& other) const
{
    if(constant != other.constant || terms.size() != other.terms.size())
        return (false);

    for(size_t i = 0; i < terms.size(); i++)
    {
        if(terms[i].index != other.terms[i].index || terms[i].value != other.terms[i].value)
            return (false);
    }

    return (true);
}

size_t OptimalityBasedBoundTighteningRelaxation::LinearFormHash::operator()(const LinearForm& form) const
{
    size_t seed = hashDouble(form.constant);

    for(auto& T : form.terms)
    {
        hashCombine(seed, std::hash<int>()(T.index));
        hashCombine(seed, hashDouble(T.value));
    }

    return (seed);
}

bool OptimalityBasedBoundTighteningRelaxation::FunctionKey::operator==(const FunctionKey& other) const
{
    return (function == other.function && argument == other.argument && parameter == other.parameter);
}

size_t OptimalityBasedBoundTighteningRelaxation::FunctionKeyHash::operator()(const FunctionKey& key) const
{
    size_t seed = std::hash<int>()(static_cast<int>(key.function));
    hashCombine(seed, std::hash<int>()(key.argument));
    hashCombine(seed, hashDouble(key.parameter));
    return (seed);
}

double OptimalityBasedBoundTighteningRelaxation::getFunctionValue(Function function, double parameter, double x)
{
    switch(function)
    {
    case Function::Exp:
        return (std::exp(x));
    case Function::Log:
        return (x > 0.0 ? std::log(x) : (x == 0.0 ? -infinity : std::nan("")));
    case Function::Power:
        return (std::pow(x, parameter));
    case Function::SignPower:
        return (x >= 0.0 ? std::pow(x, parameter) : -std::pow(-x, parameter));
    case Function::Abs:
        return (std::abs(x));
    case Function::Cosh:
        return (std::cosh(x));
    case Function::Sin:
        return (std::sin(x));
    case Function::Cos:
        return (std::cos(x));
    case Function::Tan:
        return (std::tan(x));
    case Function::ArcSin:
        return (std::asin(x));
    case Function::ArcCos:
        return (std::acos(x));
    case Function::ArcTan:
        return (std::atan(x));
    case Function::Sinh:
        return (std::sinh(x));
    case Function::Tanh:
        return (std::tanh(x));
    case Function::ErrorFunction:
        return (0.5 * std::erfc(-x / std::sqrt(2.0)));
    }

    return (std::nan(""));
}

double OptimalityBasedBoundTighteningRelaxation::getFunctionDerivative(Function function, double parameter, double x)
{
    switch(function)
    {
    case Function::Exp:
        return (std::exp(x));
    case Function::Log:
        return (x > 0.0 ? 1.0 / x : std::nan(""));
    case Function::Power:
        return (parameter * std::pow(x, parameter - 1.0));
    case Function::SignPower:
        return (parameter * std::pow(std::abs(x), parameter - 1.0));
    case Function::Abs:
        return (x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : 0.0));
    case Function::Cosh:
        return (std::sinh(x));
    case Function::Sin:
        return (std::cos(x));
    case Function::Cos:
        return (-std::sin(x));
    case Function::Tan:
        return (1.0 + std::tan(x) * std::tan(x));
    case Function::ArcSin:
        return (std::abs(x) < 1.0 ? 1.0 / std::sqrt(1.0 - x * x) : std::nan(""));
    case Function::ArcCos:
        return (std::abs(x) < 1.0 ? -1.0 / std::sqrt(1.0 - x * x) : std::nan(""));
    case Function::ArcTan:
        return (1.0 / (1.0 + x * x));
    case Function::Sinh:
        return (std::cosh(x));
    case Function::Tanh:
        return (1.0 - std::tanh(x) * std::tanh(x));
    case Function::ErrorFunction:
        return (std::exp(-0.5 * x * x) / std::sqrt(2.0 * pi));
    }

    return (std::nan(""));
}

std::optional<std::vector<double>> OptimalityBasedBoundTighteningRelaxation::getCriticalPoints(
    Function function, double slope, double lower, double upper)
{
    std::vector<double> points;

    // The points x0 + period*k in the domain
    auto addPeriodic = [&](double x0, double period)
    {
        double first = std::ceil((lower - x0) / period);
        double last = std::floor((upper - x0) / period);

        if(last - first + 1.0 > maximumNumberOfCriticalPoints)
            return (false);

        for(double k = first; k <= last; k++)
            points.push_back(x0 + period * k);

        return (true);
    };

    // The points -x0 and x0 of an even derivative
    auto addSymmetric = [&](double x0)
    {
        if(std::isfinite(x0))
        {
            points.push_back(-x0);
            points.push_back(x0);
        }
    };

    switch(function)
    {
    case Function::Sin:
        // cos(x) = s
        if(std::abs(slope) <= 1.0
            && !(addPeriodic(std::acos(slope), 2.0 * pi) && addPeriodic(-std::acos(slope), 2.0 * pi)))
            return (std::nullopt);

        break;

    case Function::Cos:
        // sin(x) = -s
        if(std::abs(slope) <= 1.0
            && !(addPeriodic(std::asin(-slope), 2.0 * pi) && addPeriodic(pi - std::asin(-slope), 2.0 * pi)))
            return (std::nullopt);

        break;

    case Function::Tan:
        // 1 + tan(x)^2 = s, in the branch of the domain
        if(slope >= 1.0)
        {
            double center = pi * std::round(0.5 * (lower + upper) / pi);
            double offset = std::atan(std::sqrt(slope - 1.0));
            points.push_back(center - offset);
            points.push_back(center + offset);
        }

        break;

    case Function::ArcSin:
        // 1/sqrt(1 - x^2) = s
        if(slope >= 1.0)
            addSymmetric(std::sqrt(1.0 - 1.0 / (slope * slope)));

        break;

    case Function::ArcCos:
        if(slope <= -1.0)
            addSymmetric(std::sqrt(1.0 - 1.0 / (slope * slope)));

        break;

    case Function::ArcTan:
        // 1/(1 + x^2) = s
        if(slope > 0.0 && slope <= 1.0)
            addSymmetric(std::sqrt(1.0 / slope - 1.0));

        break;

    case Function::Sinh:
        // cosh(x) = s
        if(slope >= 1.0)
            addSymmetric(std::acosh(slope));

        break;

    case Function::Tanh:
        // 1 - tanh(x)^2 = s
        if(slope > 0.0 && slope <= 1.0)
            addSymmetric(std::atanh(std::sqrt(1.0 - slope)));

        break;

    case Function::ErrorFunction:
        // exp(-x^2/2)/sqrt(2*pi) = s
        if(slope > 0.0 && slope * std::sqrt(2.0 * pi) <= 1.0)
            addSymmetric(std::sqrt(-2.0 * std::log(slope * std::sqrt(2.0 * pi))));

        break;

    default:
        break;
    }

    // Rounding may move a point just outside the domain, where the bounds themselves are evaluated as well
    for(auto& P : points)
        P = std::clamp(P, lower, upper);

    return (points);
}

std::optional<std::pair<double, double>> OptimalityBasedBoundTighteningRelaxation::getFunctionBounds(
    Function function, double parameter, double lower, double upper)
{
    double L = toInfinity(lower);
    double U = toInfinity(upper);
    auto value = [&](double x) { return (getFunctionValue(function, parameter, x)); };

    auto increasing = [&](double low, double high) { return (std::make_pair(value(low), value(high))); };
    auto decreasing = [&](double low, double high) { return (std::make_pair(value(high), value(low))); };

    // A function with its minimum at zero, e.g., an even power
    auto symmetric = [&]() -> std::pair<double, double>
    {
        if(L >= 0.0)
            return (increasing(L, U));

        if(U <= 0.0)
            return (decreasing(L, U));

        return (std::make_pair(value(0.0), std::max(value(L), value(U))));
    };

    std::pair<double, double> bounds;

    switch(function)
    {
    case Function::Exp:
    case Function::SignPower:
        bounds = increasing(L, U);
        break;

    case Function::Log:
        if(U <= 0.0)
            return (std::nullopt);

        bounds = increasing(std::max(L, 0.0), U);
        break;

    case Function::Abs:
    case Function::Cosh:
        bounds = symmetric();
        break;

    case Function::Power:
        if(isInteger(parameter))
        {
            if(parameter > 0.0)
            {
                bounds = isEvenInteger(parameter) ? symmetric() : increasing(L, U);
                break;
            }

            // A negative power is not defined at zero, so the domain must be on one side of it, and the bound at a
            // domain ending at zero is missing
            if(L < 0.0 && U > 0.0)
                return (std::nullopt);

            if(L >= 0.0)
            {
                if(U <= 0.0)
                    return (std::nullopt);

                bounds = { value(U), L == 0.0 ? infinity : value(L) };
            }
            else if(isEvenInteger(parameter))
                bounds = { value(L), U == 0.0 ? infinity : value(U) };
            else
                bounds = { U == 0.0 ? -infinity : value(U), value(L) };

            break;
        }

        // A noninteger power is only defined for a nonnegative base
        if(U < 0.0 || (parameter < 0.0 && U <= 0.0))
            return (std::nullopt);

        L = std::max(L, 0.0);

        if(parameter > 0.0)
            bounds = increasing(L, U);
        else
            bounds = { value(U), L == 0.0 ? infinity : value(L) };

        break;

    case Function::Sin:
    case Function::Cos:
    {
        bounds = { -1.0, 1.0 };

        if(!std::isfinite(L) || !std::isfinite(U) || U - L >= 2.0 * pi)
            break;

        // The maxima are at maximum + 2*pi*k and the minima at maximum + pi + 2*pi*k
        double maximum = (function == Function::Sin) ? 0.5 * pi : 0.0;

        if(!hasPeriodicPoint(maximum + pi, 2.0 * pi, L, U))
            bounds.first = std::min(value(L), value(U));

        if(!hasPeriodicPoint(maximum, 2.0 * pi, L, U))
            bounds.second = std::max(value(L), value(U));

        break;
    }

    case Function::Tan:
        // Only defined between two poles, at pi/2 + pi*k
        if(!std::isfinite(L) || !std::isfinite(U) || hasPeriodicPoint(0.5 * pi, pi, L, U))
            return (std::nullopt);

        bounds = increasing(L, U);
        break;

    case Function::ArcSin:
    case Function::ArcCos:
        // Only defined in [-1, 1]
        if(U < -1.0 || L > 1.0)
            return (std::nullopt);

        L = std::max(L, -1.0);
        U = std::min(U, 1.0);
        bounds = (function == Function::ArcSin) ? increasing(L, U) : decreasing(L, U);
        break;

    case Function::ArcTan:
    case Function::Sinh:
    case Function::Tanh:
    case Function::ErrorFunction:
        bounds = increasing(L, U);
        break;
    }

    return (std::make_pair(fromInfinity(bounds.first, true), fromInfinity(bounds.second, false)));
}

std::pair<double, double> OptimalityBasedBoundTighteningRelaxation::getProductBounds(
    double xL, double xU, double yL, double yU, bool isSquare)
{
    if(isSquare)
    {
        // The square of the bound nearest to zero, unless the domain contains zero
        double lower = (xL > 0.0) ? xL * xL : ((xU < 0.0) ? xU * xU : 0.0);
        double upper = (isFinite(xL) && isFinite(xU)) ? std::max(xL * xL, xU * xU) : SHOT_DBL_MAX;
        return (std::make_pair(lower, upper));
    }

    if(isFinite(xL) && isFinite(xU) && isFinite(yL) && isFinite(yU))
    {
        auto products = { xL * yL, xL * yU, xU * yL, xU * yU };
        return (std::make_pair(std::min(products), std::max(products)));
    }

    // With a missing bound, only nonnegative factors give a bound
    if(xL >= 0.0 && yL >= 0.0)
        return (std::make_pair(xL * yL, SHOT_DBL_MAX));

    return (std::make_pair(SHOT_DBL_MIN, SHOT_DBL_MAX));
}

std::pair<double, double> OptimalityBasedBoundTighteningRelaxation::getLinearFormBounds(
    const LinearForm& form, const VectorDouble& lowerBounds, const VectorDouble& upperBounds) const
{
    double lower = form.constant;
    double upper = form.constant;

    for(auto& T : form.terms)
    {
        double low = (T.value > 0.0) ? lowerBounds[T.index] : upperBounds[T.index];
        double high = (T.value > 0.0) ? upperBounds[T.index] : lowerBounds[T.index];

        lower = (isFinite(lower) && isFinite(low)) ? lower + T.value * low : SHOT_DBL_MIN;
        upper = (isFinite(upper) && isFinite(high)) ? upper + T.value * high : SHOT_DBL_MAX;
    }

    return (std::make_pair(lower, upper));
}

double OptimalityBasedBoundTighteningRelaxation::getRelaxationLowerBound(const VariablePtr& variable)
{
    double bound = variable->lowerBound;

    if(variable->properties.type == E_VariableType::Semicontinuous
        || variable->properties.type == E_VariableType::Semiinteger)
        bound = std::min(bound, 0.0);

    return (bound <= -infiniteBound || variable->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : bound);
}

double OptimalityBasedBoundTighteningRelaxation::getRelaxationUpperBound(const VariablePtr& variable)
{
    double bound = variable->upperBound;

    if(variable->properties.type == E_VariableType::Semicontinuous
        || variable->properties.type == E_VariableType::Semiinteger)
        bound = std::max(bound, 0.0);

    return (bound >= infiniteBound || variable->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : bound);
}

OptimalityBasedBoundTighteningRelaxation::OptimalityBasedBoundTighteningRelaxation(const ProblemPtr& problem)
{
    numberOfVariables = problem->allVariables.size();
    columns.reserve(numberOfVariables);
    definitions.reserve(numberOfVariables);

    for(auto& V : problem->allVariables)
    {
        columns.push_back({ "x_" + V->name, getRelaxationLowerBound(V), getRelaxationUpperBound(V) });
        definitions.emplace_back();
    }
}

void OptimalityBasedBoundTighteningRelaxation::addRow(const std::string& name, std::vector<PairIndexValue> terms,
    double constant, double lower, double upper, bool isDefinition)
{
    rows.push_back({ name, std::move(terms), isFinite(lower) ? lower - constant : SHOT_DBL_MIN,
        isFinite(upper) ? upper - constant : SHOT_DBL_MAX, isDefinition });
}

void OptimalityBasedBoundTighteningRelaxation::addEnvelopeRow(
    const std::string& name, std::vector<PairIndexValue> terms, double lower, double upper)
{
    if(!std::isfinite(lower) && lower != SHOT_DBL_MIN)
        lower = SHOT_DBL_MIN;

    if(!std::isfinite(upper) && upper != SHOT_DBL_MAX)
        upper = SHOT_DBL_MAX;

    // A term with a small contribution over the bounds of its column is replaced by its extreme values
    std::vector<PairIndexValue> keptTerms;

    for(auto& T : terms)
    {
        if(T.value == 0.0)
            continue;

        if(!std::isfinite(T.value))
        {
            numberOfSkippedEnvelopeRows++;
            return;
        }

        double columnLower = columns[T.index].lowerBound;
        double columnUpper = columns[T.index].upperBound;

        if(isFinite(columnLower) && isFinite(columnUpper)
            && std::abs(T.value) * std::max(std::abs(columnLower), std::abs(columnUpper)) <= minimumTermContribution)
        {
            if(isFinite(lower))
                lower -= std::max(T.value * columnLower, T.value * columnUpper);

            if(isFinite(upper))
                upper -= std::min(T.value * columnLower, T.value * columnUpper);

            continue;
        }

        keptTerms.push_back(T);
    }

    double largest = 0.0;
    double smallest = SHOT_DBL_MAX;

    for(auto& T : keptTerms)
    {
        largest = std::max(largest, std::abs(T.value));
        smallest = std::min(smallest, std::abs(T.value));
    }

    bool isConstantTooLarge = (isFinite(lower) && std::abs(lower) > maximumEnvelopeConstant)
        || (isFinite(upper) && std::abs(upper) > maximumEnvelopeConstant);

    if(keptTerms.empty() || largest > maximumCoefficientRatio * smallest || isConstantTooLarge
        || (!isFinite(lower) && !isFinite(upper)))
    {
        numberOfSkippedEnvelopeRows++;
        return;
    }

    rows.push_back({ name, std::move(keptTerms), lower, upper, true });
    numberOfEnvelopeRows++;
}

int OptimalityBasedBoundTighteningRelaxation::getProductColumn(int first, int second)
{
    auto [x, y] = std::minmax(first, second);
    std::uint64_t key
        = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32) | static_cast<std::uint32_t>(y);

    if(auto found = productColumns.find(key); found != productColumns.end())
        return (found->second);

    int z = static_cast<int>(columns.size());
    std::string name = "z_" + std::to_string(x) + "_" + std::to_string(y);

    // The bounds of the column are valid for bounds of any size, unlike the envelope rows
    auto [lower, upper] = getProductBounds(
        columns[x].lowerBound, columns[x].upperBound, columns[y].lowerBound, columns[y].upperBound, x == y);
    columns.push_back({ name, getColumnLowerBound(lower), getColumnUpperBound(upper) });

    double xL = getEnvelopeLowerBound(columns[x].lowerBound);
    double xU = getEnvelopeUpperBound(columns[x].upperBound);
    double yL = getEnvelopeLowerBound(columns[y].lowerBound);
    double yU = getEnvelopeUpperBound(columns[y].upperBound);

    Definition definition;
    definition.kind = Definition::Kind::Product;
    definition.first = x;
    definition.second = y;
    definitions.push_back(definition);

    if(x == y)
    {
        // The tangents at the bounds and the midpoint underestimate x^2: z >= 2a*x - a^2
        std::vector<double> points;

        if(isFinite(xL))
            points.push_back(xL);

        if(isFinite(xU))
            points.push_back(xU);

        if(isFinite(xL) && isFinite(xU))
            points.push_back(0.5 * (xL + xU));

        // The rows need unique names, e.g., for Cbc
        for(size_t k = 0; k < points.size(); k++)
        {
            double a = points[k];

            if(a != 0.0)
                addEnvelopeRow(name + "_t" + std::to_string(k), { { z, 1.0 }, { x, -2.0 * a } }, -a * a, SHOT_DBL_MAX);
        }

        // The secant overestimates x^2 over a finite domain: z <= (xL + xU)*x - xL*xU
        if(isFinite(xL) && isFinite(xU))
            addEnvelopeRow(name + "_s", { { z, 1.0 }, { x, -(xL + xU) } }, SHOT_DBL_MIN, -xL * xU);
    }
    else
    {
        // The McCormick envelope: z >= xL*y + yL*x - xL*yL, z >= xU*y + yU*x - xU*yU,
        // z <= xU*y + yL*x - xU*yL and z <= xL*y + yU*x - xL*yU
        if(isFinite(xL) && isFinite(yL))
            addEnvelopeRow(name + "_u1", { { z, 1.0 }, { y, -xL }, { x, -yL } }, -xL * yL, SHOT_DBL_MAX);

        if(isFinite(xU) && isFinite(yU))
            addEnvelopeRow(name + "_u2", { { z, 1.0 }, { y, -xU }, { x, -yU } }, -xU * yU, SHOT_DBL_MAX);

        if(isFinite(xU) && isFinite(yL))
            addEnvelopeRow(name + "_o1", { { z, 1.0 }, { y, -xU }, { x, -yL } }, SHOT_DBL_MIN, -xU * yL);

        if(isFinite(xL) && isFinite(yU))
            addEnvelopeRow(name + "_o2", { { z, 1.0 }, { y, -xL }, { x, -yU } }, SHOT_DBL_MIN, -xL * yU);
    }

    productColumns.emplace(key, z);
    numberOfProductColumns++;
    return (z);
}

std::optional<int> OptimalityBasedBoundTighteningRelaxation::getFunctionColumn(
    Function function, int argument, double parameter)
{
    FunctionKey key { function, argument, parameter == 0.0 ? 0.0 : parameter };

    if(auto found = functionColumns.find(key); found != functionColumns.end())
        return (found->second);

    auto bounds = getFunctionBounds(function, parameter, columns[argument].lowerBound, columns[argument].upperBound);

    // E.g., the logarithm of a column without positive values
    if(!bounds)
        return (std::nullopt);

    int z = static_cast<int>(columns.size());
    std::string name = "f_" + std::to_string(z);
    columns.push_back({ name, getColumnLowerBound(bounds->first), getColumnUpperBound(bounds->second) });

    Definition definition;
    definition.kind = Definition::Kind::Function;
    definition.first = argument;
    definition.function = function;
    definition.parameter = parameter;
    definitions.push_back(definition);

    functionColumns.emplace(key, z);
    numberOfFunctionColumns++;

    // The domain where the function is defined, from which its curvature is decided
    double L = columns[argument].lowerBound;
    double U = columns[argument].upperBound;

    bool isNonnegativeDomain = (function == Function::Log) || (function == Function::Power && !isInteger(parameter))
        || (function == Function::Power && parameter < 0.0 && L >= 0.0);

    if(isNonnegativeDomain && L < 0.0)
        L = 0.0;

    if(function == Function::ArcSin || function == Function::ArcCos)
    {
        L = std::max(L, -1.0);
        U = std::min(U, 1.0);
    }

    if(function >= Function::Sin)
    {
        L = getEnvelopeLowerBound(L);
        U = getEnvelopeUpperBound(U);

        if(isFinite(L) && isFinite(U) && L < U)
            addFixedSlopeRows(name, function, z, argument, L, U);

        return (z);
    }

    // The curvature over the domain decides which rows are valid
    Curvature curvature = Curvature::None;

    switch(function)
    {
    case Function::Exp:
    case Function::Abs:
    case Function::Cosh:
        curvature = Curvature::Convex;
        break;

    case Function::Log:
        curvature = Curvature::Concave;
        break;

    case Function::SignPower:
        if(L >= 0.0)
            curvature = (parameter >= 1.0) ? Curvature::Convex : Curvature::Concave;
        else if(U <= 0.0)
            curvature = (parameter >= 1.0) ? Curvature::Concave : Curvature::Convex;

        break;

    case Function::Power:
        if(isInteger(parameter) && parameter > 0.0)
        {
            if(isEvenInteger(parameter) || L >= 0.0)
                curvature = Curvature::Convex;
            else if(U <= 0.0)
                curvature = Curvature::Concave;
        }
        else if(isInteger(parameter))
        {
            if(L >= 0.0 || isEvenInteger(parameter))
                curvature = Curvature::Convex;
            else
                curvature = Curvature::Concave;
        }
        else
        {
            curvature = (parameter > 1.0 || parameter < 0.0) ? Curvature::Convex : Curvature::Concave;
        }

        break;

    default:
        break;
    }

    // An odd power or a sign power with an exponent above one is concave for x <= 0 and convex for x >= 0
    bool isOddPower
        = (function == Function::Power && isInteger(parameter) && parameter > 1.0 && !isEvenInteger(parameter))
        || (function == Function::SignPower && parameter > 1.0);

    if(isOddPower && L < 0.0 && U > 0.0)
    {
        addOddPowerRows(name, function, parameter, z, argument, getEnvelopeLowerBound(L), getEnvelopeUpperBound(U));
        return (z);
    }

    // |x| >= x and |x| >= -x everywhere
    if(function == Function::Abs)
    {
        addEnvelopeRow(name + "_p", { { z, 1.0 }, { argument, -1.0 } }, 0.0, SHOT_DBL_MAX);
        addEnvelopeRow(name + "_n", { { z, 1.0 }, { argument, 1.0 } }, 0.0, SHOT_DBL_MAX);
    }

    if(curvature == Curvature::None || (isFinite(L) && isFinite(U) && L >= U))
        return (z);

    // The rows are only built from bounds that are not too large
    L = getEnvelopeLowerBound(L);
    U = getEnvelopeUpperBound(U);

    // The tangents at the bounds and the midpoint underestimate a convex function and overestimate a concave one:
    // z >= f(a) + f'(a)*(x - a) or z <= f(a) + f'(a)*(x - a). Points where the function or its derivative is not
    // finite, e.g., the logarithm at zero, are skipped.
    std::vector<double> points;

    if(isFinite(L))
        points.push_back(L);

    if(isFinite(U))
        points.push_back(U);

    if(isFinite(L) && isFinite(U))
        points.push_back(0.5 * (L + U));

    for(size_t k = 0; k < points.size(); k++)
    {
        double a = points[k];
        double value = getFunctionValue(function, parameter, a);
        double slope = getFunctionDerivative(function, parameter, a);

        if(!std::isfinite(value) || !std::isfinite(slope))
            continue;

        double constant = value - slope * a;

        if(curvature == Curvature::Convex)
            addEnvelopeRow(
                name + "_t" + std::to_string(k), { { z, 1.0 }, { argument, -slope } }, constant, SHOT_DBL_MAX);
        else
            addEnvelopeRow(
                name + "_t" + std::to_string(k), { { z, 1.0 }, { argument, -slope } }, SHOT_DBL_MIN, constant);
    }

    // The secant overestimates a convex function and underestimates a concave one over a finite domain
    if(isFinite(L) && isFinite(U))
    {
        double valueL = getFunctionValue(function, parameter, L);
        double valueU = getFunctionValue(function, parameter, U);

        if(std::isfinite(valueL) && std::isfinite(valueU))
        {
            double slope = (valueU - valueL) / (U - L);
            double constant = valueL - slope * L;

            if(curvature == Curvature::Convex)
                addEnvelopeRow(name + "_s", { { z, 1.0 }, { argument, -slope } }, SHOT_DBL_MIN, constant);
            else
                addEnvelopeRow(name + "_s", { { z, 1.0 }, { argument, -slope } }, constant, SHOT_DBL_MAX);
        }
    }

    return (z);
}

void OptimalityBasedBoundTighteningRelaxation::addFixedSlopeRows(
    const std::string& name, Function function, int column, int argument, double lower, double upper)
{
    std::vector<double> slopes;

    auto addSlope = [&](double slope)
    {
        // A row with slope zero only repeats a bound of the column
        if(std::isfinite(slope) && slope != 0.0 && std::find(slopes.begin(), slopes.end(), slope) == slopes.end())
            slopes.push_back(slope);
    };

    for(double a : { lower, upper, 0.5 * (lower + upper) })
        addSlope(getFunctionDerivative(function, 0.0, a));

    addSlope((getFunctionValue(function, 0.0, upper) - getFunctionValue(function, 0.0, lower)) / (upper - lower));

    for(size_t k = 0; k < slopes.size(); k++)
    {
        double slope = slopes[k];

        auto points = getCriticalPoints(function, slope, lower, upper);

        if(!points)
            continue;

        points->push_back(lower);
        points->push_back(upper);

        // The minimum and maximum of f(x) - s*x are at the bounds or where f'(x) = s
        double minimum = infinity;
        double maximum = -infinity;

        for(double x : *points)
        {
            double difference = getFunctionValue(function, 0.0, x) - slope * x;
            minimum = std::min(minimum, difference);
            maximum = std::max(maximum, difference);
        }

        if(!std::isfinite(minimum) || !std::isfinite(maximum))
            continue;

        std::string suffix = std::to_string(k);
        addEnvelopeRow(name + "_l" + suffix, { { column, 1.0 }, { argument, -slope } }, minimum, SHOT_DBL_MAX);
        addEnvelopeRow(name + "_u" + suffix, { { column, 1.0 }, { argument, -slope } }, SHOT_DBL_MIN, maximum);
    }
}

void OptimalityBasedBoundTighteningRelaxation::addOddPowerRows(
    const std::string& name, Function function, double parameter, int column, int argument, double lower, double upper)
{
    auto value = [&](double x) { return (getFunctionValue(function, parameter, x)); };
    auto derivative = [&](double x) { return (getFunctionDerivative(function, parameter, x)); };

    // The minimum or maximum of f(x) - s*x over the domain is at a finite bound or where f'(x) = p*|x|^(p-1) = s, so
    // that the rows are valid also when the slope is rounded
    auto getExtreme = [&](double slope, bool isMinimum)
    {
        double radius = std::pow(slope / parameter, 1.0 / (parameter - 1.0));
        double extreme = isMinimum ? infinity : -infinity;

        for(double x : { lower, upper, -radius, radius })
        {
            if(!isFinite(x) || x < lower || x > upper)
                continue;

            double difference = value(x) - slope * x;
            extreme = isMinimum ? std::min(extreme, difference) : std::max(extreme, difference);
        }

        return (extreme);
    };

    auto addRows = [&](const std::string& suffix, const std::vector<double>& slopes, bool isUnderestimator)
    {
        for(size_t k = 0; k < slopes.size(); k++)
        {
            double slope = slopes[k];

            if(!std::isfinite(slope) || slope <= 0.0)
                continue;

            double constant = getExtreme(slope, isUnderestimator);

            if(!std::isfinite(constant))
                continue;

            if(isUnderestimator)
            {
                addEnvelopeRow(name + suffix + std::to_string(k), { { column, 1.0 }, { argument, -slope } }, constant,
                    SHOT_DBL_MAX);
            }
            else
            {
                addEnvelopeRow(name + suffix + std::to_string(k), { { column, 1.0 }, { argument, -slope } },
                    SHOT_DBL_MIN, constant);
            }
        }
    };

    double ratio = getOddPowerTangentRatio(parameter);

    // The convex envelope is the line from (L, f(L)) that touches f at t = -c*L, and f itself from t on, or the secant
    // if t >= U. Its rows are this line and the tangents at U and between t and U.
    if(isFinite(lower))
    {
        double tangentPoint = -ratio * lower;

        if(isFinite(upper) && tangentPoint >= upper)
            addRows("_l", { (value(upper) - value(lower)) / (upper - lower) }, true);
        else if(isFinite(upper))
            addRows(
                "_l", { derivative(tangentPoint), derivative(upper), derivative(0.5 * (tangentPoint + upper)) }, true);
        else
            addRows("_l", { derivative(tangentPoint) }, true);
    }

    // The concave envelope is its mirror image, with the line from (U, f(U)) that touches f at -c*U
    if(isFinite(upper))
    {
        double tangentPoint = -ratio * upper;

        if(isFinite(lower) && tangentPoint <= lower)
            addRows("_u", { (value(upper) - value(lower)) / (upper - lower) }, false);
        else if(isFinite(lower))
            addRows(
                "_u", { derivative(tangentPoint), derivative(lower), derivative(0.5 * (tangentPoint + lower)) }, false);
        else
            addRows("_u", { derivative(tangentPoint) }, false);
    }
}

int OptimalityBasedBoundTighteningRelaxation::getColumn(const LinearForm& form)
{
    if(form.terms.size() == 1 && form.terms[0].value == 1.0 && form.constant == 0.0)
        return (form.terms[0].index);

    if(auto found = linearColumns.find(form); found != linearColumns.end())
        return (found->second);

    int w = static_cast<int>(columns.size());

    // The bounds over the bounds of the columns of the form, in time linear in its size
    double lower = form.constant;
    double upper = form.constant;

    for(auto& T : form.terms)
    {
        double low = (T.value > 0.0) ? columns[T.index].lowerBound : columns[T.index].upperBound;
        double high = (T.value > 0.0) ? columns[T.index].upperBound : columns[T.index].lowerBound;

        lower = (isFinite(lower) && isFinite(low)) ? lower + T.value * low : SHOT_DBL_MIN;
        upper = (isFinite(upper) && isFinite(high)) ? upper + T.value * high : SHOT_DBL_MAX;
    }

    columns.push_back({ "w_" + std::to_string(w), getColumnLowerBound(lower), getColumnUpperBound(upper) });

    Definition definition;
    definition.kind = Definition::Kind::Linear;
    definition.linearForm = static_cast<int>(linearForms.size());
    definitions.push_back(definition);
    linearForms.push_back(form);

    // w - sum(terms) = constant
    std::vector<PairIndexValue> terms { { w, 1.0 } };

    for(auto& T : form.terms)
        terms.push_back({ T.index, -T.value });

    addRow("w_" + std::to_string(w), std::move(terms), -form.constant, 0.0, 0.0, true);

    linearColumns.emplace(form, w);
    numberOfLinearColumns++;
    return (w);
}

std::optional<OptimalityBasedBoundTighteningRelaxation::LinearForm> OptimalityBasedBoundTighteningRelaxation::multiply(
    const LinearForm& first, const LinearForm& second)
{
    auto scale = [](LinearForm form, double factor)
    {
        for(auto& T : form.terms)
            T.value *= factor;

        form.constant *= factor;
        form.normalize();
        return (form);
    };

    if(first.terms.empty())
        return (scale(second, first.constant));

    if(second.terms.empty())
        return (scale(first, second.constant));

    LinearForm result;
    result.terms.push_back({ getProductColumn(getColumn(first), getColumn(second)), 1.0 });
    return (result);
}

std::optional<OptimalityBasedBoundTighteningRelaxation::LinearForm> OptimalityBasedBoundTighteningRelaxation::getPower(
    const LinearForm& base, double power)
{
    if(!std::isfinite(power))
        return (std::nullopt);

    if(base.terms.empty())
    {
        double value = std::pow(base.constant, power);

        if(!std::isfinite(value))
            return (std::nullopt);

        LinearForm result;
        result.constant = value;
        return (result);
    }

    if(power == 0.0)
    {
        LinearForm result;
        result.constant = 1.0;
        return (result);
    }

    if(power == 1.0)
        return (base);

    // A square is a product, which shares its column with the same product in the quadratic terms
    if(power == 2.0)
        return (multiply(base, base));

    auto column = getFunctionColumn(Function::Power, getColumn(base), power);

    if(!column)
        return (std::nullopt);

    LinearForm result;
    result.terms.push_back({ *column, 1.0 });
    return (result);
}

std::optional<OptimalityBasedBoundTighteningRelaxation::LinearForm>
    OptimalityBasedBoundTighteningRelaxation::getLinearForm(const NonlinearExpressionPtr& expression)
{
    auto applyFunction
        = [&](Function function, const NonlinearExpressionPtr& child, double parameter) -> std::optional<LinearForm>
    {
        auto argument = getRelaxedLinearForm(child);

        if(!argument)
            return (std::nullopt);

        LinearForm result;

        if(argument->terms.empty())
        {
            result.constant = getFunctionValue(function, parameter, argument->constant);

            if(!std::isfinite(result.constant))
                return (std::nullopt);

            return (result);
        }

        auto column = getFunctionColumn(function, getColumn(*argument), parameter);

        if(!column)
            return (std::nullopt);

        result.terms.push_back({ *column, 1.0 });
        return (result);
    };

    switch(expression->getType())
    {
    case E_NonlinearExpressionTypes::Constant:
    {
        LinearForm result;
        result.constant = std::static_pointer_cast<ExpressionConstant>(expression)->constant;
        return (result);
    }

    case E_NonlinearExpressionTypes::Variable:
    {
        LinearForm result;
        result.terms.push_back({ std::static_pointer_cast<ExpressionVariable>(expression)->variable->getIndex(), 1.0 });
        return (result);
    }

    case E_NonlinearExpressionTypes::Negate:
    {
        auto child = getRelaxedLinearForm(std::static_pointer_cast<ExpressionUnary>(expression)->child);

        if(!child)
            return (std::nullopt);

        LinearForm negated;
        negated.constant = -1.0;
        return (multiply(negated, *child));
    }

    case E_NonlinearExpressionTypes::Sum:
    {
        LinearForm result;

        for(auto& C : std::static_pointer_cast<ExpressionGeneral>(expression)->children)
        {
            auto child = getRelaxedLinearForm(C);

            if(!child)
                return (std::nullopt);

            result.terms.insert(result.terms.end(), child->terms.begin(), child->terms.end());
            result.constant += child->constant;
        }

        result.normalize();
        return (result);
    }

    case E_NonlinearExpressionTypes::Product:
    {
        LinearForm result;
        result.constant = 1.0;

        for(auto& C : std::static_pointer_cast<ExpressionGeneral>(expression)->children)
        {
            auto child = getRelaxedLinearForm(C);

            if(!child)
                return (std::nullopt);

            auto product = multiply(result, *child);

            if(!product)
                return (std::nullopt);

            result = std::move(*product);
        }

        return (result);
    }

    case E_NonlinearExpressionTypes::Divide:
    {
        auto divide = std::static_pointer_cast<ExpressionBinary>(expression);
        auto numerator = getRelaxedLinearForm(divide->firstChild);
        auto denominator = getRelaxedLinearForm(divide->secondChild);

        if(!numerator || !denominator)
            return (std::nullopt);

        if(denominator->terms.empty() && denominator->constant == 0.0)
            return (std::nullopt);

        // u/v = u*t with t = 1/v, whose envelope needs the bounds of v on one side of zero
        auto inverse = getPower(*denominator, -1.0);

        if(!inverse)
            return (std::nullopt);

        return (multiply(*numerator, *inverse));
    }

    case E_NonlinearExpressionTypes::Invert:
    {
        auto child = getRelaxedLinearForm(std::static_pointer_cast<ExpressionUnary>(expression)->child);
        return (child ? getPower(*child, -1.0) : std::nullopt);
    }

    case E_NonlinearExpressionTypes::Square:
    {
        auto child = getRelaxedLinearForm(std::static_pointer_cast<ExpressionUnary>(expression)->child);
        return (child ? getPower(*child, 2.0) : std::nullopt);
    }

    case E_NonlinearExpressionTypes::SquareRoot:
    {
        auto child = getRelaxedLinearForm(std::static_pointer_cast<ExpressionUnary>(expression)->child);
        return (child ? getPower(*child, 0.5) : std::nullopt);
    }

    case E_NonlinearExpressionTypes::Power:
    {
        auto power = std::static_pointer_cast<ExpressionBinary>(expression);
        auto exponent = getLinearForm(power->secondChild);

        if(exponent && exponent->terms.empty())
        {
            auto base = getRelaxedLinearForm(power->firstChild);
            return (base ? getPower(*base, exponent->constant) : std::nullopt);
        }

        // A positive constant to a variable power, c^y = exp(log(c)*y). A variable base with a variable exponent has
        // no envelope.
        auto base = getLinearForm(power->firstChild);

        if(!base || !base->terms.empty() || !(base->constant > 0.0))
            return (std::nullopt);

        if(!exponent)
            exponent = getRelaxedLinearForm(power->secondChild);

        if(!exponent)
            return (std::nullopt);

        if(base->constant == 1.0)
        {
            LinearForm one;
            one.constant = 1.0;
            return (one);
        }

        LinearForm scaledExponent;
        scaledExponent.constant = std::log(base->constant);

        auto argument = multiply(scaledExponent, *exponent);

        if(!argument)
            return (std::nullopt);

        auto column = getFunctionColumn(Function::Exp, getColumn(*argument), 0.0);

        if(!column)
            return (std::nullopt);

        LinearForm result;
        result.terms.push_back({ *column, 1.0 });
        return (result);
    }

    case E_NonlinearExpressionTypes::Exp:
        return (applyFunction(Function::Exp, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::Log:
        return (applyFunction(Function::Log, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::Abs:
        return (applyFunction(Function::Abs, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::Cosh:
        return (applyFunction(Function::Cosh, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::Sin:
        return (applyFunction(Function::Sin, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::Cos:
        return (applyFunction(Function::Cos, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::Tan:
        return (applyFunction(Function::Tan, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::ArcSin:
        return (applyFunction(Function::ArcSin, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::ArcCos:
        return (applyFunction(Function::ArcCos, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::ArcTan:
        return (applyFunction(Function::ArcTan, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::Sinh:
        return (applyFunction(Function::Sinh, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::Tanh:
        return (applyFunction(Function::Tanh, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::ErrorFunction:
        return (
            applyFunction(Function::ErrorFunction, std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.0));

    case E_NonlinearExpressionTypes::SignPower:
    {
        auto signPower = std::static_pointer_cast<ExpressionSignPower>(expression);

        if(!(signPower->exponent > 0.0))
            return (std::nullopt);

        return (applyFunction(Function::SignPower, signPower->child, signPower->exponent));
    }

    default:
        return (std::nullopt);
    }
}

std::optional<OptimalityBasedBoundTighteningRelaxation::LinearForm>
    OptimalityBasedBoundTighteningRelaxation::getRelaxedLinearForm(const NonlinearExpressionPtr& expression)
{
    if(auto form = getLinearForm(expression))
        return (form);

    auto column = getEnclosureColumn(expression);

    if(!column)
        return (std::nullopt);

    LinearForm result;
    result.terms.push_back({ *column, 1.0 });
    return (result);
}

std::optional<int> OptimalityBasedBoundTighteningRelaxation::getEnclosureColumn(
    const NonlinearExpressionPtr& expression)
{
    if(auto found = enclosureColumns.find(expression.get()); found != enclosureColumns.end())
        return (found->second);

    VectorDouble lowerBounds(numberOfVariables);
    VectorDouble upperBounds(numberOfVariables);

    for(size_t i = 0; i < numberOfVariables; i++)
    {
        lowerBounds[i] = columns[i].lowerBound;
        upperBounds[i] = columns[i].upperBound;
    }

    auto bounds = getEnclosureBounds(expression, lowerBounds, upperBounds);

    if(!bounds)
        return (std::nullopt);

    int z = static_cast<int>(columns.size());
    columns.push_back(
        { "e_" + std::to_string(z), getColumnLowerBound(bounds->first), getColumnUpperBound(bounds->second) });

    Definition definition;
    definition.kind = Definition::Kind::Enclosure;
    definition.expression = expression;
    definitions.push_back(definition);

    enclosureColumns.emplace(expression.get(), z);
    numberOfEnclosureColumns++;
    return (z);
}

std::optional<std::pair<double, double>> OptimalityBasedBoundTighteningRelaxation::getEnclosureBounds(
    const NonlinearExpressionPtr& expression, const VectorDouble& lowerBounds, const VectorDouble& upperBounds) const
{
    IntervalVector intervals;
    intervals.reserve(numberOfVariables);

    for(size_t i = 0; i < numberOfVariables; i++)
        intervals.emplace_back(lowerBounds[i], upperBounds[i]);

    try
    {
        auto interval = expression->calculate(intervals);

        if(!isValidInterval(interval))
            return (std::nullopt);

        return (std::make_pair(interval.l(), interval.u()));
    }
    catch(const IntervalError&)
    {
        return (std::nullopt);
    }
}

std::optional<OptimalityBasedBoundTighteningRelaxation::LinearForm>
    OptimalityBasedBoundTighteningRelaxation::getFunctionForm(const LinearTerms& linearTerms,
        const QuadraticTerms* quadraticTerms, const MonomialTerms* monomialTerms, const SignomialTerms* signomialTerms,
        const NonlinearExpressionPtr& nonlinearExpression)
{
    LinearForm form;

    for(auto& T : linearTerms)
        form.terms.push_back({ T->variable->getIndex(), T->coefficient });

    if(quadraticTerms)
    {
        for(auto& T : *quadraticTerms)
        {
            form.terms.push_back(
                { getProductColumn(T->firstVariable->getIndex(), T->secondVariable->getIndex()), T->coefficient });
        }
    }

    if(monomialTerms)
    {
        for(auto& T : *monomialTerms)
        {
            LinearForm product;
            product.constant = T->coefficient;

            for(auto& V : T->variables)
            {
                LinearForm factor;
                factor.terms.push_back({ V->getIndex(), 1.0 });

                auto result = multiply(product, factor);

                if(!result)
                    return (std::nullopt);

                product = std::move(*result);
            }

            form.terms.insert(form.terms.end(), product.terms.begin(), product.terms.end());
            form.constant += product.constant;
        }
    }

    if(signomialTerms)
    {
        for(auto& T : *signomialTerms)
        {
            LinearForm product;
            product.constant = T->coefficient;

            for(auto& E : T->elements)
            {
                LinearForm base;
                base.terms.push_back({ E->variable->getIndex(), 1.0 });

                auto factor = getPower(base, E->power);

                if(!factor)
                    return (std::nullopt);

                auto result = multiply(product, *factor);

                if(!result)
                    return (std::nullopt);

                product = std::move(*result);
            }

            form.terms.insert(form.terms.end(), product.terms.begin(), product.terms.end());
            form.constant += product.constant;
        }
    }

    if(nonlinearExpression)
    {
        auto expression = getRelaxedLinearForm(nonlinearExpression);

        if(!expression)
            return (std::nullopt);

        form.terms.insert(form.terms.end(), expression->terms.begin(), expression->terms.end());
        form.constant += expression->constant;
    }

    form.normalize();
    return (form);
}

bool OptimalityBasedBoundTighteningRelaxation::addConstraint(const NumericConstraintPtr& constraint)
{
    auto linearConstraint = std::dynamic_pointer_cast<LinearConstraint>(constraint);

    if(!linearConstraint)
        return (false);

    auto quadraticConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(constraint);
    auto nonlinearConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(constraint);

    // E.g., external functions
    if(nonlinearConstraint && nonlinearConstraint->properties.hasNonalgebraicPart)
        return (false);

    bool hasQuadraticTerms = quadraticConstraint && !quadraticConstraint->quadraticTerms.empty();

    bool hasNonlinearParts = nonlinearConstraint
        && (!nonlinearConstraint->monomialTerms.empty() || !nonlinearConstraint->signomialTerms.empty()
            || nonlinearConstraint->nonlinearExpression);

    auto form = getFunctionForm(linearConstraint->linearTerms,
        quadraticConstraint ? &quadraticConstraint->quadraticTerms : nullptr,
        nonlinearConstraint ? &nonlinearConstraint->monomialTerms : nullptr,
        nonlinearConstraint ? &nonlinearConstraint->signomialTerms : nullptr,
        nonlinearConstraint ? nonlinearConstraint->nonlinearExpression : nullptr);

    if(!form)
        return (false);

    addRow(constraint->name, std::move(form->terms), constraint->constant + form->constant, constraint->valueLHS,
        constraint->valueRHS, false);

    if(hasNonlinearParts)
        numberOfNonlinearConstraints++;
    else if(hasQuadraticTerms)
        numberOfQuadraticConstraints++;
    else
        numberOfLinearConstraints++;

    return (true);
}

bool OptimalityBasedBoundTighteningRelaxation::addObjectiveCutoff(
    const std::shared_ptr<ObjectiveFunction>& objective, double cutoff)
{
    auto linearObjective = std::dynamic_pointer_cast<LinearObjectiveFunction>(objective);

    if(!linearObjective || objective->properties.hasNonalgebraicPart)
        return (false);

    auto quadraticObjective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective);
    auto nonlinearObjective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective);

    auto form = getFunctionForm(linearObjective->linearTerms,
        quadraticObjective ? &quadraticObjective->quadraticTerms : nullptr,
        nonlinearObjective ? &nonlinearObjective->monomialTerms : nullptr,
        nonlinearObjective ? &nonlinearObjective->signomialTerms : nullptr,
        nonlinearObjective ? nonlinearObjective->nonlinearExpression : nullptr);

    if(!form)
        return (false);

    if(form->terms.empty())
        return (true);

    bool isMinimize = objective->properties.isMinimize;

    addRow("objective_cutoff", std::move(form->terms), objective->constant + form->constant,
        isMinimize ? SHOT_DBL_MIN : cutoff, isMinimize ? cutoff : SHOT_DBL_MAX, false);

    return (true);
}

bool OptimalityBasedBoundTighteningRelaxation::build(IMIPSolver& solver) const
{
    for(auto& C : columns)
    {
        if(!solver.addVariable(C.name, E_VariableType::Real, C.lowerBound, C.upperBound, 0.0))
            return (false);
    }

    if(!solver.initializeObjective() || !solver.finalizeObjective(true))
        return (false);

    for(auto& R : rows)
    {
        if(!solver.initializeConstraint())
            return (false);

        for(auto& T : R.terms)
        {
            if(!solver.addLinearTermToConstraint(T.value, T.index))
                return (false);
        }

        if(!solver.finalizeConstraint(R.name, R.lowerBound, R.upperBound))
            return (false);
    }

    return (solver.finalizeProblem());
}

std::optional<double> OptimalityBasedBoundTighteningRelaxation::calculateSafeBound(int target, bool isMinimize,
    VectorDouble& rowDuals, const VectorDouble& lowerBounds, const VectorDouble& upperBounds,
    VectorDouble& reducedCosts) const
{
    reducedCosts.assign(columns.size(), 0.0);
    reducedCosts[target] = 1.0;
    double bound = 0.0;
    double magnitude = 0.0;

    // A row whose side needed by the sign of its dual value is missing gets the dual value zero
    for(size_t i = 0; i < rows.size(); i++)
    {
        double dual = rowDuals[i];

        if(dual == 0.0)
            continue;

        double side = ((dual > 0.0) == isMinimize) ? rows[i].lowerBound : rows[i].upperBound;

        if(!isFinite(side))
        {
            rowDuals[i] = 0.0;
            continue;
        }

        bound += dual * side;
        magnitude += std::abs(dual * side);

        for(auto& T : rows[i].terms)
            reducedCosts[T.index] -= dual * T.value;
    }

    bool isValid = true;

    for(size_t j = 0; j < columns.size(); j++)
    {
        double reducedCost = reducedCosts[j];

        if(reducedCost == 0.0)
            continue;

        double columnBound = ((reducedCost > 0.0) == isMinimize) ? lowerBounds[j] : upperBounds[j];

        if(!isFinite(columnBound))
        {
            isValid = false;
            continue;
        }

        bound += reducedCost * columnBound;
        magnitude += std::abs(reducedCost * columnBound);
    }

    if(!isValid || !std::isfinite(bound))
        return (std::nullopt);

    // The rounding errors of the sum are covered by an allowance
    return (bound + (isMinimize ? -1.0 : 1.0) * 1e-12 * magnitude);
}

bool OptimalityBasedBoundTighteningRelaxation::repairDuals(bool isMinimize, VectorDouble& rowDuals,
    VectorDouble& reducedCosts, const VectorDouble& lowerBounds, const VectorDouble& upperBounds,
    const std::vector<std::vector<PairIndexValue>>& columnRows) const
{
    // A bound at least as large as a missing bound of the relaxation is not useful in the safe bound
    auto isUsable = [](double bound) { return (isFinite(bound) && std::abs(bound) < infiniteBound); };

    // Whether a positive or negative reduced cost of a column multiplies a usable bound
    auto isPositiveUsable
        = [&](int column) { return (isUsable(isMinimize ? lowerBounds[column] : upperBounds[column])); };
    auto isNegativeUsable
        = [&](int column) { return (isUsable(isMinimize ? upperBounds[column] : lowerBounds[column])); };

    // A reduced cost of a sign is kept this far from zero, so that its rounding errors in the sum that calculates it
    // do not change its sign. A margin is calculated when first needed and again after a shift of one of the rows of
    // its column, since a column can be in many rows with many columns.
    VectorDouble margins(columns.size(), -1.0);

    auto getMargin = [&](int column)
    {
        if(margins[column] < 0.0)
        {
            double scale = 1.0;

            for(auto& [row, coefficient] : columnRows[column])
                scale += std::abs(rowDuals[row] * coefficient);

            margins[column] = 1e-12 * scale;
        }

        return (margins[column]);
    };

    bool isRepaired = false;

    for(size_t j = 0; j < columns.size(); j++)
    {
        int column = static_cast<int>(j);
        double reducedCost = reducedCosts[j];

        if(reducedCost == 0.0 || (reducedCost > 0.0 ? isPositiveUsable(column) : isNegativeUsable(column)))
            continue;

        // The shift of the dual value of a row changes the reduced cost r of each of its columns with coefficient a to
        // r - shift*a. Each column whose reduced cost has a sign that multiplies a bound that is not usable limits the
        // shift, as does the side of the row for the sign of its new dual value. The shift closest to zero within these
        // limits is used, in the row where it is smallest, so that a repair does not move the residual to another
        // column of the row.
        int bestRow = -1;
        double bestShift = 0.0;

        for(auto& entry : columnRows[j])
        {
            int row = entry.index;
            double lowest = -infinity;
            double highest = infinity;

            for(auto& T : rows[row].terms)
            {
                bool positiveUsable = isPositiveUsable(T.index);
                bool negativeUsable = isNegativeUsable(T.index);

                if(T.value == 0.0 || (positiveUsable && negativeUsable))
                    continue;

                // The new reduced cost must be in [low, high]: of the sign whose bound is usable, or zero if neither
                // is. A reduced cost that is not zero already, e.g., of the column repaired, keeps a margin from zero.
                double current = reducedCosts[T.index];
                double margin = (T.index == column || current != 0.0) ? getMargin(T.index) : 0.0;
                double low = 0.0;
                double high = 0.0;

                if(positiveUsable)
                {
                    low = margin;
                    high = infinity;
                }
                else if(negativeUsable)
                {
                    low = -infinity;
                    high = -margin;
                }

                // current - shift*a in [low, high]
                double first = (current - low) / T.value;
                double second = (current - high) / T.value;

                lowest = std::max(lowest, std::min(first, second));
                highest = std::min(highest, std::max(first, second));

                // The interval only shrinks, so the row cannot be used once it is empty or only contains zero
                if(lowest > highest || (lowest >= 0.0 && highest <= 0.0))
                    break;
            }

            // The side of the row for the sign of its new dual value must exist
            double dual = rowDuals[row];

            if(!isFinite(isMinimize ? rows[row].lowerBound : rows[row].upperBound))
                highest = std::min(highest, -dual);

            if(!isFinite(isMinimize ? rows[row].upperBound : rows[row].lowerBound))
                lowest = std::max(lowest, -dual);

            if(!(lowest <= highest))
                continue;

            double shift = std::clamp(0.0, lowest, highest);

            if(!std::isfinite(shift) || shift == 0.0)
                continue;

            if(bestRow < 0 || std::abs(shift) < std::abs(bestShift))
            {
                bestRow = row;
                bestShift = shift;
            }
        }

        if(bestRow < 0)
            continue;

        rowDuals[bestRow] += bestShift;

        // The reduced costs are updated so that the next columns see the shift; they are calculated again afterwards
        for(auto& T : rows[bestRow].terms)
            reducedCosts[T.index] -= bestShift * T.value;

        for(auto& T : rows[bestRow].terms)
            margins[T.index] = -1.0;

        isRepaired = true;
    }

    return (isRepaired);
}

std::optional<double> OptimalityBasedBoundTighteningRelaxation::getSafeBound(int target, bool isMinimize,
    const VectorDouble& duals, const VectorDouble& lowerBounds, const VectorDouble& upperBounds) const
{
    if(duals.size() != rows.size())
        return (std::nullopt);

    // Each repair can move a residual to a column of the shifted row, which the next round repairs
    constexpr int maximumRepairRounds = 3;

    std::optional<double> best;
    std::vector<std::vector<PairIndexValue>> columnRows;
    VectorDouble rowDuals(rows.size());
    VectorDouble reducedCosts;

    for(double sign : { 1.0, -1.0 })
    {
        for(size_t i = 0; i < rows.size(); i++)
            rowDuals[i] = std::isfinite(duals[i]) ? sign * duals[i] : 0.0;

        // The dual values that are tiny compared with the largest one are rounding errors of the LP solver, and are
        // set to zero, since each of them needs a bound of every column in its row, e.g., a missing or huge one. The
        // bound is valid for any dual values.
        double largestDual = 0.0;

        for(double D : rowDuals)
            largestDual = std::max(largestDual, std::abs(D));

        for(double& D : rowDuals)
        {
            if(std::abs(D) <= 1e-12 * largestDual)
                D = 0.0;
        }

        for(int round = 0;; round++)
        {
            auto bound = calculateSafeBound(target, isMinimize, rowDuals, lowerBounds, upperBounds, reducedCosts);

            if(bound && (!best || (isMinimize ? *bound > *best : *bound < *best)))
                best = bound;

            if(round == maximumRepairRounds)
                break;

            // The rows of each column, for both signs
            if(columnRows.empty())
            {
                columnRows.resize(columns.size());

                for(size_t i = 0; i < rows.size(); i++)
                {
                    for(auto& T : rows[i].terms)
                        columnRows[T.index].push_back({ static_cast<int>(i), T.value });
                }
            }

            if(!repairDuals(isMinimize, rowDuals, reducedCosts, lowerBounds, upperBounds, columnRows))
                break;
        }
    }

    return (best);
}

void OptimalityBasedBoundTighteningRelaxation::getValidColumnBounds(
    const ProblemPtr& problem, VectorDouble& lowerBounds, VectorDouble& upperBounds) const
{
    lowerBounds.clear();
    upperBounds.clear();
    lowerBounds.reserve(columns.size());
    upperBounds.reserve(columns.size());

    for(auto& V : problem->allVariables)
    {
        double lower = V->lowerBound;
        double upper = V->upperBound;

        if(V->properties.type == E_VariableType::Semicontinuous || V->properties.type == E_VariableType::Semiinteger)
        {
            lower = std::min(lower, 0.0);
            upper = std::max(upper, 0.0);
        }

        lowerBounds.push_back(V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : lower);
        upperBounds.push_back(V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : upper);
    }

    // Each auxiliary column is created after the columns of its definition
    for(size_t j = lowerBounds.size(); j < columns.size(); j++)
    {
        auto& definition = definitions[j];
        double lower = SHOT_DBL_MIN;
        double upper = SHOT_DBL_MAX;

        switch(definition.kind)
        {
        case Definition::Kind::Product:
        {
            auto bounds = getProductBounds(lowerBounds[definition.first], upperBounds[definition.first],
                lowerBounds[definition.second], upperBounds[definition.second], definition.first == definition.second);
            lower = bounds.first;
            upper = bounds.second;
            break;
        }

        case Definition::Kind::Function:
        {
            if(auto bounds = getFunctionBounds(definition.function, definition.parameter, lowerBounds[definition.first],
                   upperBounds[definition.first]))
            {
                lower = bounds->first;
                upper = bounds->second;
            }

            break;
        }

        case Definition::Kind::Linear:
        {
            auto bounds = getLinearFormBounds(linearForms[definition.linearForm], lowerBounds, upperBounds);
            lower = bounds.first;
            upper = bounds.second;
            break;
        }

        case Definition::Kind::Enclosure:
        {
            if(auto bounds = getEnclosureBounds(definition.expression, lowerBounds, upperBounds))
            {
                lower = bounds->first;
                upper = bounds->second;
            }

            break;
        }

        case Definition::Kind::Variable:
            break;
        }

        // A bound that has overflowed is missing. The bounds of the column in the relaxation are valid as well.
        lower = fromInfinity(lower, true);
        upper = fromInfinity(upper, false);

        lowerBounds.push_back(std::max(lower, columns[j].lowerBound));
        upperBounds.push_back(std::min(upper, columns[j].upperBound));
    }
}

VectorDouble OptimalityBasedBoundTighteningRelaxation::calculateColumnValues(const VectorDouble& point) const
{
    VectorDouble values(point);
    values.resize(columns.size(), 0.0);

    for(size_t j = point.size(); j < columns.size(); j++)
    {
        auto& definition = definitions[j];

        switch(definition.kind)
        {
        case Definition::Kind::Product:
            values[j] = values[definition.first] * values[definition.second];
            break;

        case Definition::Kind::Function:
            values[j] = getFunctionValue(definition.function, definition.parameter, values[definition.first]);
            break;

        case Definition::Kind::Linear:
        {
            auto& form = linearForms[definition.linearForm];
            double value = form.constant;

            for(auto& T : form.terms)
                value += T.value * values[T.index];

            values[j] = value;
            break;
        }

        case Definition::Kind::Enclosure:
            values[j] = definition.expression->calculate(point);
            break;

        case Definition::Kind::Variable:
            break;
        }
    }

    return (values);
}

} // namespace SHOT
