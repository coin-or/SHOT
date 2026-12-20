/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Enums.h"
#include "../Structs.h"

#include "NonlinearExpressions.h"
#include "Terms.h"

#include <string>
#include <vector>

namespace SHOT
{

// Why a function has the convexity that was detected, written after its convexity in originalproblem.txt and
// reformulatedproblem.txt. The reasons are only found in debug mode, since they are only written there.

std::string getConvexityName(E_Convexity convexity);

// Whether the reasons are found, i.e., whether the owner problem is in debug mode
bool isConvexityReasonNeeded(const std::weak_ptr<Problem>& ownerProblem);

// The rule at the root of the expression, e.g., "perspective" or "exponential of a linear argument", if it is convex,
// concave or linear. Otherwise the subexpression where the detection stopped, i.e., the one that is neither although
// none of its children is nonconvex or unknown, with the convexities and bounds of its children.
std::string getExpressionConvexityReason(const NonlinearExpressionPtr& expression);

// The check that decided the convexity: the signs of squares, only bilinear terms, or the extreme eigenvalues
std::string getQuadraticConvexityReason(QuadraticTerms& terms, double eigenvalueTolerance);

// The first term that is nonconvex or unknown, or the first convex and concave terms if they are mixed
std::string getMonomialConvexityReason(MonomialTerms& terms);
std::string getSignomialConvexityReason(SignomialTerms& terms);

// Collects the convexity of each part of a function, e.g., its quadratic terms, with the reason, and gives the reason
// for the convexity of the whole function
class FunctionConvexityReason
{
public:
    // The owner problem of the function gives the tolerance of the eigenvalues
    explicit FunctionConvexityReason(const std::weak_ptr<Problem>& ownerProblem);

    void add(const std::string& part, E_Convexity convexity, const std::string& reason);

    void addQuadraticTerms(QuadraticTerms& terms);

    // The monomial and signomial terms and the nonlinear expression, which may be empty
    void addNonlinearParts(
        MonomialTerms& monomialTerms, SignomialTerms& signomialTerms, const NonlinearExpressionPtr& expression);

    // The parts that are nonconvex or unknown, the convex and concave parts if they are mixed, or else all parts that
    // are not linear
    std::string get(E_Convexity functionConvexity) const;

private:
    struct Part
    {
        std::string name;
        E_Convexity convexity;
        std::string reason;
    };

    std::vector<Part> parts;
    double eigenvalueTolerance = 1e-5;
};

// The reason for a constraint L <= f(x) <= U, which is nonconvex for a convex f(x) with a lower bound L, given the
// reason for the convexity of f(x)
std::string getConstraintConvexityReason(E_Convexity constraintConvexity, E_Convexity functionConvexity,
    const std::string& functionReason, bool hasLowerBound, bool hasUpperBound);

} // namespace SHOT
