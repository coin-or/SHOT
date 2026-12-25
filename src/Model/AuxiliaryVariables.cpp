/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "AuxiliaryVariables.h"

#include "spdlog/fmt/fmt.h"

namespace SHOT
{
void AuxiliaryVariable::takeOwnership(const ProblemPtr& owner)
{
    Variable::takeOwnership(owner);

    // The terms and the expression defining the value belong to the same problem
    linearTerms.takeOwnership(owner);
    quadraticTerms.takeOwnership(owner);
    monomialTerms.takeOwnership(owner);
    signomialTerms.takeOwnership(owner);

    if(nonlinearExpression)
        nonlinearExpression->takeOwnership(owner);
}

double AuxiliaryVariable::calculate(const VectorDouble& point) const
{
    // Linear interpolation gives one at the selected integer and zero at the other integers, without a polynomial.
    if(properties.auxiliaryType == E_AuxiliaryVariableType::IntegerDiscretization && linearTerms.size() > 0)
        return std::max(1.0 - std::abs(constant + linearTerms.calculate(point)), 0.0);

    // The sign binary of an absolute value is one if the argument is nonnegative and zero otherwise. The binary of a
    // complementarity constraint x * y = 0 has the expression |x| - |y|, so that it is one if x may be nonzero.
    if((properties.auxiliaryType == E_AuxiliaryVariableType::AbsoluteValueSign
           || properties.auxiliaryType == E_AuxiliaryVariableType::Complementarity)
        && nonlinearExpression)
        return (nonlinearExpression->calculate(point) >= 0.0 ? 1.0 : 0.0);

    // The binary of a variable in a SOS1 set has the expression |x| minus the absolute values of the other variables,
    // so that it is one if x is the nonzero variable and zero if all the variables are
    if(properties.auxiliaryType == E_AuxiliaryVariableType::SpecialOrderedSet1 && nonlinearExpression)
        return (nonlinearExpression->calculate(point) > 0.0 ? 1.0 : 0.0);

    double value = constant;

    value += linearTerms.calculate(point);
    value += quadraticTerms.calculate(point);
    value += monomialTerms.calculate(point);
    value += signomialTerms.calculate(point);

    if(nonlinearExpression)
        value += nonlinearExpression->calculate(point);

    return value;
}

Interval AuxiliaryVariable::calculate(const IntervalVector& intervalVector) const
{
    if(properties.auxiliaryType == E_AuxiliaryVariableType::AbsoluteValueSign
        || properties.auxiliaryType == E_AuxiliaryVariableType::IntegerDiscretization
        || properties.auxiliaryType == E_AuxiliaryVariableType::Complementarity
        || properties.auxiliaryType == E_AuxiliaryVariableType::SpecialOrderedSet1)
        return (Interval(0.0, 1.0));

    Interval interval = constant;

    interval += linearTerms.calculate(intervalVector);
    interval += quadraticTerms.calculate(intervalVector);
    interval += monomialTerms.calculate(intervalVector);
    interval += signomialTerms.calculate(intervalVector);

    if(nonlinearExpression)
        interval += nonlinearExpression->calculate(intervalVector);

    return interval;
}

std::ostream& operator<<(std::ostream& stream, AuxiliaryVariablePtr var)
{
    std::stringstream type;

    switch(var->properties.type)
    {
    case(E_VariableType::Real):
        type << "C ";
        break;

    case(E_VariableType::Binary):
        type << "B ";
        break;

    case(E_VariableType::Integer):
        type << "I ";
        break;

    case(E_VariableType::Semicontinuous):
        type << "SC";
        break;

    case(E_VariableType::Semiinteger):
        type << "SI";
        break;

    default:
        type << "? ";
        break;
    }

    std::stringstream contains;

    if(var->properties.inObjectiveFunction)
        contains << "O";
    else
        contains << " ";

    if(var->properties.inLinearConstraints)
        contains << "L";
    else
        contains << " ";

    if(var->properties.inQuadraticConstraints)
        contains << "Q";
    else
        contains << " ";

    if(var->properties.inNonlinearConstraints)
        contains << "N";
    else
        contains << " ";

    std::stringstream inTerms;

    if(var->properties.inLinearTerms)
        inTerms << "L";
    else
        inTerms << " ";

    if(var->properties.inQuadraticTerms)
        inTerms << "Q";
    else
        inTerms << " ";

    if(var->properties.inMonomialTerms)
        inTerms << "M";
    else
        inTerms << " ";

    if(var->properties.inSignomialTerms)
        inTerms << "S";
    else
        inTerms << "    ";

    if(var->properties.inNonlinearExpression)
        inTerms << "N";
    else
        inTerms << " ";

    std::stringstream auxtype;

    switch(var->properties.auxiliaryType)
    {
    case E_AuxiliaryVariableType::NonlinearObjectiveFunction:
        auxtype << "nonlinear obj. aux. var.";
        break;

    case E_AuxiliaryVariableType::NonlinearExpressionPartitioning:
        auxtype << "nonlinear sum part.";
        break;

    case E_AuxiliaryVariableType::MonomialTermsPartitioning:
        auxtype << "monomial sum part.";
        break;

    case E_AuxiliaryVariableType::SignomialTermsPartitioning:
        auxtype << "signomial sum part.";
        break;

    case E_AuxiliaryVariableType::SquareTermsPartitioning:
        auxtype << "square terms part.";
        break;

    case E_AuxiliaryVariableType::ContinuousBilinear:
        auxtype << "cont. bilinear lin.";
        break;

    case E_AuxiliaryVariableType::BinaryBilinear:
        auxtype << "bin bilinear lin.";
        break;

    case E_AuxiliaryVariableType::BinaryContinuousBilinear:
        auxtype << "mixed bin./cont. bilinear lin.";
        break;

    case E_AuxiliaryVariableType::IntegerBilinear:
        auxtype << "int. bilinear lin.";
        break;

    case E_AuxiliaryVariableType::IntegerDiscretization:
        auxtype << "int. discretization";
        break;

    case E_AuxiliaryVariableType::BinaryMonomial:
        auxtype << "bin. monomial lin.";
        break;

    case E_AuxiliaryVariableType::BinaryMonomialFactor:
        auxtype << "bin. monomial factor";
        break;

    case E_AuxiliaryVariableType::AbsoluteValue:
        auxtype << "abs. value ref.";
        break;

    case E_AuxiliaryVariableType::AbsoluteValueSign:
        auxtype << "abs. value sign";
        break;

    case E_AuxiliaryVariableType::EigenvalueDecomposition:
        auxtype << "eigenval. decomp. ref.";
        break;

    case E_AuxiliaryVariableType::LDLDecomposition:
        auxtype << "LDL decomp. ref.";
        break;

    case E_AuxiliaryVariableType::LinearArgument:
        auxtype << "linear argument ref.";
        break;

    case E_AuxiliaryVariableType::QuadraticArgument:
        auxtype << "quadratic argument ref.";
        break;

    case E_AuxiliaryVariableType::Complementarity:
        auxtype << "complementarity ref.";
        break;

    case E_AuxiliaryVariableType::ComplementaritySOS1:
        auxtype << "complementarity SOS1";
        break;

    case E_AuxiliaryVariableType::SpecialOrderedSet1:
        auxtype << "SOS1 binary";
        break;

    default:
        auxtype << "unspecified aux. var.";
        break;
    }

    stream << fmt::format("[{:>6d},{:<1s}] [{:<4s}] [{:<5s}]\t{:>12f}  {:1s} <= {:^16s}  <= {:1s} {:<12f} {:>30s}",
        var->getIndex(), type.str(), contains.str(), inTerms.str(),
        (var->properties.type == E_VariableType::Semicontinuous || var->properties.type == E_VariableType::Semiinteger)
            ? var->semiBound
            : var->lowerBound,
        var->properties.hasLowerBoundBeenTightened ? "*" : " ", var->name,
        var->properties.hasUpperBoundBeenTightened ? "*" : " ", var->upperBound, auxtype.str());

    return stream;
}

} // namespace SHOT
