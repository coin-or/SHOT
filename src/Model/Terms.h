/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "../Environment.h"
#include "../Enums.h"
#include "../Structs.h"
#include "../Utilities.h"

#include "Variables.h"

#include <cstddef>
#include <functional>
#include <memory>
#include <unordered_map>
#include <vector>

namespace SHOT
{

// The variables of e.g. a quadratic term, used as the key when terms of the same variables are merged. The pointers
// are used directly, since a variable is represented by one object in a problem.
using VariablePair = std::pair<Variable*, Variable*>;

struct VariablePairHash
{
    size_t operator()(const VariablePair& pair) const
    {
        return (std::hash<Variable*>()(pair.first) * 31 + std::hash<Variable*>()(pair.second));
    }
};

// The variables of a monomial term, and the variables and powers of a signomial term, sorted so that the key is
// independent of the order of the factors. Used as the key when terms of the same factors are merged.
using MonomialKey = std::vector<Variable*>;
using SignomialKey = std::vector<std::pair<Variable*, double>>;

struct MonomialKeyHash
{
    size_t operator()(const MonomialKey& key) const
    {
        size_t hash = key.size();

        for(auto* V : key)
            hash = hash * 31 + std::hash<Variable*>()(V);

        return (hash);
    }
};

struct SignomialKeyHash
{
    size_t operator()(const SignomialKey& key) const
    {
        size_t hash = key.size();

        for(auto& [V, power] : key)
            hash = (hash * 31 + std::hash<Variable*>()(V)) * 31 + std::hash<double>()(power);

        return (hash);
    }
};

// The variables in the order that makes the pair independent of the order they are given in
inline VariablePair getVariablePair(const VariablePtr& firstVariable, const VariablePtr& secondVariable)
{
    return (std::less<Variable*>()(firstVariable.get(), secondVariable.get())
            ? VariablePair(firstVariable.get(), secondVariable.get())
            : VariablePair(secondVariable.get(), firstVariable.get()));
}

class Term
{
public:
    double coefficient;

    std::weak_ptr<Problem> ownerProblem;

    virtual ~Term() = default;

    virtual double calculate(const VectorDouble& point) const = 0;

    virtual Interval calculate(const IntervalVector& intervalVector) const = 0;

    virtual Interval getBounds();

    virtual void takeOwnership(const ProblemPtr& owner) = 0;

    virtual E_Convexity getConvexity() const = 0;

    virtual E_Monotonicity getMonotonicity() const = 0;
};

class LinearTerm final : public Term
{
private:
public:
    VariablePtr variable;

    LinearTerm() = default;

    LinearTerm(double coeff, VariablePtr var)
    {
        coefficient = coeff;
        variable = var;
    }

    inline double calculate(const VectorDouble& point) const override
    {
        double value = coefficient * variable->calculate(point);
        return value;
    }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        Interval value = coefficient * variable->calculate(intervalVector);
        return value;
    }

    inline void takeOwnership(const ProblemPtr& owner) override
    {
        assert(ownerProblem.expired() || (ownerProblem.lock().get() == owner.get()));

        ownerProblem = owner;
    }

    E_Convexity getConvexity() const override { return E_Convexity::Linear; };

    E_Monotonicity getMonotonicity() const override
    {
        if(coefficient > 0)
            return (E_Monotonicity::Nondecreasing);
        else if(coefficient < 0)
            return (E_Monotonicity::Nonincreasing);
        else
            return (E_Monotonicity::Constant);
    };
};

using LinearTermPtr = std::shared_ptr<LinearTerm>;

inline std::ostream& operator<<(std::ostream& stream, LinearTermPtr term)
{
    if(term->coefficient == 1.0)
    {
        stream << " +";
    }
    else if(term->coefficient == -1.0)
    {
        stream << " -";
    }
    else if(term->coefficient == 0.0)
    {
        stream << " +0.0*";
    }
    else if(term->coefficient > 0)
    {
        stream << " +" << term->coefficient << '*';
    }
    else
    {
        stream << " " << term->coefficient << '*';
    }

    stream << term->variable->name;
    return stream;
}

template <class T> class Terms : public std::vector<T>
{
protected:
    E_Convexity convexity = E_Convexity::NotSet;
    E_Monotonicity monotonicity = E_Monotonicity::NotSet;

    std::weak_ptr<Problem> ownerProblem;

    virtual void updateConvexity() = 0;

    void updateMonotonicity()
    {
        monotonicity = E_Monotonicity::Constant;

        for(auto& TERM : *this)
            monotonicity = Utilities::combineMonotonicity(monotonicity, TERM->getMonotonicity());
    };

public:
    virtual ~Terms() = default;

    using std::vector<T>::operator[];

    using std::vector<T>::at;
    using std::vector<T>::begin;
    using std::vector<T>::clear;
    using std::vector<T>::end;
    using std::vector<T>::erase;
    using std::vector<T>::push_back;
    using std::vector<T>::reserve;
    using std::vector<T>::resize;
    using std::vector<T>::size;

    Terms() = default;
    Terms(const Terms&) = default;
    Terms(Terms&&) = default;
    Terms& operator=(const Terms&) = default;
    Terms& operator=(Terms&&) = default;
    Terms(std::initializer_list<T> terms)
    {
        for(auto& TE : terms)
            (*this).push_back(TE);
    };

    // The terms are taken as they are, as push_back does, so several terms of the same variables are kept. They are
    // merged when the container is given to the add(Terms) of another container, which is what such a container is
    // built for
    explicit Terms(std::vector<T> terms) : std::vector<T>(std::move(terms)) { };

    double calculate(const VectorDouble& point) const
    {
        double value = 0.0;
        for(auto& TERM : *this)
        {
            value += TERM->calculate(point);
        }

        return value;
    }

    Interval calculate(const IntervalVector& intervalVector) const
    {
        Interval value = Interval(0.0, 0.0);
        for(auto& TERM : *this)
        {
            value += TERM->calculate(intervalVector);
        }

        return value;
    }

    Interval getBounds() const
    {
        Interval bounds(0.0, 0.0);

        for(auto const& TERM : *this)
        {
            bounds += TERM->getBounds();
        }

        return bounds;
    }

    inline void takeOwnership(const ProblemPtr& owner)
    {
        ownerProblem = owner;

        for(auto& TERM : *this)
        {
            TERM->takeOwnership(owner);
        }
    }

    inline E_Convexity getConvexity()
    {
        if(convexity == E_Convexity::NotSet)
            updateConvexity();

        return (convexity);
    }

    inline E_Monotonicity getMonotonicity()
    {
        if(monotonicity == E_Monotonicity::NotSet)
            updateMonotonicity();

        return (monotonicity);
    }

    // Marks the convexity and monotonicity as not calculated, for when a term is added without add()
    inline void invalidateProperties()
    {
        convexity = E_Convexity::NotSet;
        monotonicity = E_Monotonicity::NotSet;
    }

    inline bool checkAllForConvexityType(E_Convexity convexityType)
    {
        for(auto& TERM : (*this))
        {
            if(TERM->getConvexity() != convexityType)
                return (false);
        }

        return (true);
    }
};

class LinearTerms : public Terms<LinearTermPtr>
{
private:
    void updateConvexity() override { convexity = E_Convexity::Linear; };

public:
    using std::vector<LinearTermPtr>::operator[];

    using std::vector<LinearTermPtr>::at;
    using std::vector<LinearTermPtr>::begin;
    using std::vector<LinearTermPtr>::clear;
    using std::vector<LinearTermPtr>::end;
    using std::vector<LinearTermPtr>::erase;
    using std::vector<LinearTermPtr>::push_back;
    using std::vector<LinearTermPtr>::reserve;
    using std::vector<LinearTermPtr>::resize;
    using std::vector<LinearTermPtr>::size;

    LinearTerms() = default;
    explicit LinearTerms(std::vector<LinearTermPtr> terms) : Terms<LinearTermPtr>(std::move(terms)) { };

    void add(LinearTermPtr term)
    {
        auto variable = term->variable;

        // In case there are multiple terms of the same variable
        auto it = std::find_if((*this).begin(), (*this).end(),
            [&variable](const LinearTermPtr& ptr) { return ptr->variable == variable; });

        if(it != (*this).end())
            it->get()->coefficient += term->coefficient;
        else
            (*this).push_back(term);

        monotonicity = E_Monotonicity::NotSet;
    }

    void add(const LinearTerms& terms)
    {
        if(terms.size() == 0)
            return;

        // Adding the terms to themselves would push_back into the container being iterated over, so a copy is added
        if(&terms == this)
        {
            LinearTerms ownTerms = terms;
            add(ownTerms);
            return;
        }

        // The terms are found through a hash map instead of the linear search in add(term)
        std::unordered_map<Variable*, size_t> termIndexes;
        termIndexes.reserve(size() + terms.size());

        for(size_t i = 0; i < size(); i++)
            termIndexes.emplace((*this)[i]->variable.get(), i);

        for(auto& TERM : terms)
        {
            auto [it, isNew] = termIndexes.emplace(TERM->variable.get(), size());

            if(isNew)
                (*this).push_back(TERM);
            else
                (*this)[it->second]->coefficient += TERM->coefficient;
        }

        monotonicity = E_Monotonicity::NotSet;
    }

    SparseVariableVector calculateGradient([[maybe_unused]] const VectorDouble& point) const
    {
        SparseVariableVector gradient;

        for(auto& T : (*this))
        {
            if(T->coefficient == 0.0)
                continue;

            auto element = gradient.emplace(T->variable, T->coefficient);
            if(!element.second)
            {
                // Element already exists for the variable
                element.first->second += T->coefficient;
            }
        }

        return gradient;
    };
};

class QuadraticTerm final : public Term
{
public:
    VariablePtr firstVariable;
    VariablePtr secondVariable;

    bool isBilinear = false;
    bool isSquare = false;
    bool isBinary = false; // Binary times binary
    bool isInteger = false; // Integer times integer (non binary variables)

    QuadraticTerm() = default;

    QuadraticTerm(double coeff, VariablePtr variable1, VariablePtr variable2)
    {
        coefficient = coeff;
        firstVariable = variable1;
        secondVariable = variable2;

        if(firstVariable != secondVariable)
        {
            isBilinear = true;
        }
        else
        {
            isSquare = true;
        }

        if(firstVariable->properties.type == E_VariableType::Binary
            && secondVariable->properties.type == E_VariableType::Binary)
        {
            isBinary = true;
        }
        else if(firstVariable->properties.type == E_VariableType::Integer
            && secondVariable->properties.type == E_VariableType::Integer)
        {
            isInteger = true;
        }
        else if(firstVariable->properties.type == E_VariableType::Semiinteger
            && secondVariable->properties.type == E_VariableType::Semiinteger)
        {
            isInteger = true;
        }
    };

    inline double calculate(const VectorDouble& point) const override
    {
        double value = coefficient * firstVariable->calculate(point) * secondVariable->calculate(point);
        return value;
    };

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        if(isSquare)
            return (coefficient * pow(firstVariable->calculate(intervalVector), 2));

        Interval value
            = coefficient * firstVariable->calculate(intervalVector) * secondVariable->calculate(intervalVector);
        return value;
    }

    inline void takeOwnership(const ProblemPtr& owner) override
    {
        assert(ownerProblem.expired() || (ownerProblem.lock().get() == owner.get()));
        assert(firstVariable->ownerProblem.expired() || (firstVariable->ownerProblem.lock().get() == owner.get()));
        assert(secondVariable->ownerProblem.expired() || (secondVariable->ownerProblem.lock().get() == owner.get()));

        ownerProblem = owner;
    }

    E_Convexity getConvexity() const override
    {
        if(firstVariable == secondVariable)
        {
            if(coefficient > 0)
            {
                return (E_Convexity::Convex);
            }
            else if(coefficient < 0)
            {
                return (E_Convexity::Concave);
            }
            else
            {
                return (E_Convexity::Linear);
            }
        }

        return (E_Convexity::Nonconvex);
    }

    E_Monotonicity getMonotonicity() const override
    {
        if(coefficient > 0)
        {
            return (E_Monotonicity::Nondecreasing);
        }
        else if(coefficient < 0)
        {
            return (E_Monotonicity::Nonincreasing);
        }
        else
            return (E_Monotonicity::Constant);
    };
};

using QuadraticTermPtr = std::shared_ptr<QuadraticTerm>;

inline std::ostream& operator<<(std::ostream& stream, QuadraticTermPtr term)
{
    if(term->coefficient == 1.0)
    {
        stream << " +";
    }
    else if(term->coefficient == -1.0)
    {
        stream << " -";
    }
    else if(term->coefficient == 0.0)
    {
        stream << " +0.0*";
    }
    else if(term->coefficient > 0)
    {
        stream << " +" << term->coefficient << '*';
    }
    else
    {
        stream << " " << term->coefficient << '*';
    }

    if(term->firstVariable == term->secondVariable)
        stream << term->firstVariable->name << "^2";
    else
        stream << term->firstVariable->name << '*' << term->secondVariable->name;

    return stream;
}

// The matrix data of quadratic terms is defined in QuadraticTermsMatrixData.h, so that the files that include this
// header do not need to parse Eigen
struct QuadraticTermsMatrixData;

// Owns the matrix data of quadratic terms, which is copied with the terms
class QuadraticTermsMatrixDataPtr
{
public:
    QuadraticTermsMatrixDataPtr();
    QuadraticTermsMatrixDataPtr(const QuadraticTermsMatrixDataPtr& other);
    QuadraticTermsMatrixDataPtr(QuadraticTermsMatrixDataPtr&& other);
    QuadraticTermsMatrixDataPtr& operator=(const QuadraticTermsMatrixDataPtr& other);
    QuadraticTermsMatrixDataPtr& operator=(QuadraticTermsMatrixDataPtr&& other) noexcept;
    ~QuadraticTermsMatrixDataPtr();

    QuadraticTermsMatrixData* operator->() const { return (pointer.get()); }
    QuadraticTermsMatrixData& operator*() const { return (*pointer); }

private:
    // Never null, also after a move, since the terms can be used again after they have been moved from
    std::unique_ptr<QuadraticTermsMatrixData> pointer;
};

class QuadraticTerms : public Terms<QuadraticTermPtr>
{
private:
    void updateConvexity() override;

    // Where a term adds its values in the gradient of the terms
    struct GradientElement
    {
        QuadraticTerm* term;
        double* firstElement;
        double* secondElement; // Is nullptr when the variable of the term is squared, since there is only one then
    };

    // The Hessian, which does not depend on the point since the function is quadratic
    SparseVariableMatrix cachedHessian;
    bool hessianCalculated = false;

    // The gradient and, for each term, where in it the term adds its values. The structure only depends on the
    // variables of the terms, so it is kept and only the values are updated in the following points.
    SparseVariableVector cachedGradient;
    std::vector<GradientElement> gradientElements;
    bool gradientStructureCreated = false;

    // Creates the map of the gradient and finds the elements of it that each term adds to
    void createGradientStructure();

public:
    double minEigenValue = SHOT::SHOT_DBL_MAX;
    double maxEigenValue = SHOT::SHOT_DBL_MIN;
    bool minEigenValueWithinTolerance = false;
    bool maxEigenValueWithinTolerance = false;

    bool allSquares = false;
    bool allPositive = false;
    bool allNegative = false;
    bool allBilinear = false;

    // Larger matrices are checked for convexity with sparse factorizations instead of their eigenvalues, which are
    // then only computed if needed, by computeEigenvectors()
    static constexpr int maximumSizeForDenseConvexityCheck = 100;

    // The factorizations are dense for a matrix with at least this share of nonzeros in its lower triangle and at
    // most this many variables, since the sparse factorization of a dense matrix is many times slower than a dense
    // one; the dense matrix takes 200 MB for 5000 variables
    static constexpr double minimumDensityForDenseFactorization = 0.1;
    static constexpr int maximumSizeForDenseFactorization = 5000;

    // The matrix of the terms, its eigenvalues and eigenvectors, and the factor L of its LDL factorization
    QuadraticTermsMatrixDataPtr matrixData;

    bool eigenvectorsComputed = false;
    VectorDouble LDLDiag;
    bool LDLFactorizationPerformed = false;
    bool LDLFactorizationSuccessful = false;

    // The number of nonzeros below the diagonal of L, known from the symbolic factorization, and whether the
    // factorization was skipped since L would have been too dense
    std::ptrdiff_t LDLFactorNonzeros = 0;
    bool LDLFactorizationTooDense = false;

    // The fill limit of performLDLFactorization() only applies to factors with more nonzeros than this, since smaller
    // ones are fast to calculate even if they are dense
    static constexpr std::ptrdiff_t minimumNonzerosForLDLFillLimit = 1000000;

    std::map<VariablePtr, int, VariableIndexComparator> variableMap;

    using std::vector<QuadraticTermPtr>::operator[];

    using std::vector<QuadraticTermPtr>::at;
    using std::vector<QuadraticTermPtr>::begin;
    using std::vector<QuadraticTermPtr>::clear;
    using std::vector<QuadraticTermPtr>::end;
    using std::vector<QuadraticTermPtr>::erase;
    using std::vector<QuadraticTermPtr>::push_back;
    using std::vector<QuadraticTermPtr>::reserve;
    using std::vector<QuadraticTermPtr>::resize;
    using std::vector<QuadraticTermPtr>::size;

    QuadraticTerms() = default;
    explicit QuadraticTerms(std::vector<QuadraticTermPtr> terms) : Terms<QuadraticTermPtr>(std::move(terms)) { };

    // Also marks the values calculated from the terms as not valid
    inline void invalidateProperties()
    {
        Terms<QuadraticTermPtr>::invalidateProperties();
        invalidateCachedValues();
    }

    // The cached Hessian and the structure of the cached gradient are only valid as long as the terms and their
    // coefficients are unchanged
    inline void invalidateCachedValues()
    {
        hessianCalculated = false;
        gradientStructureCreated = false;
    }

    void add(QuadraticTermPtr term)
    {
        auto firstVariable = term->firstVariable;
        auto secondVariable = term->secondVariable;

        // In case there are multiple terms of the same variable
        auto it = std::find_if((*this).begin(), (*this).end(),
            [&firstVariable, &secondVariable](const QuadraticTermPtr& ptr)
            {
                return (((ptr->firstVariable == firstVariable) && (ptr->secondVariable == secondVariable))
                    || ((ptr->firstVariable == secondVariable) && (ptr->secondVariable == firstVariable)));
            });

        if(it != (*this).end())
        {
            it->get()->coefficient += term->coefficient;
        }
        else
        {
            (*this).push_back(term);
        }

        convexity = E_Convexity::NotSet;
        monotonicity = E_Monotonicity::NotSet;
        invalidateCachedValues();
    }

    void add(const QuadraticTerms& terms)
    {
        if(terms.size() == 0)
            return;

        // Adding the terms to themselves would push_back into the container being iterated over, so a copy is added
        if(&terms == this)
        {
            QuadraticTerms ownTerms = terms;
            add(ownTerms);
            return;
        }

        // The terms are found through a hash map instead of the linear search in add(term)
        std::unordered_map<VariablePair, size_t, VariablePairHash> termIndexes;
        termIndexes.reserve(size() + terms.size());

        for(size_t i = 0; i < size(); i++)
            termIndexes.emplace(getVariablePair((*this)[i]->firstVariable, (*this)[i]->secondVariable), i);

        for(auto& TERM : terms)
        {
            auto [it, isNew] = termIndexes.emplace(getVariablePair(TERM->firstVariable, TERM->secondVariable), size());

            if(isNew)
                (*this).push_back(TERM);
            else
                (*this)[it->second]->coefficient += TERM->coefficient;
        }

        convexity = E_Convexity::NotSet;
        monotonicity = E_Monotonicity::NotSet;
        invalidateCachedValues();
    }

    SparseVariableVector calculateGradient(const VectorDouble& point) { return (getGradient(point)); }

    // The gradient has the same structure in every point, since it only depends on the variables of the terms, so
    // the map and the elements each term adds to are only created once. Invalidated by invalidateProperties().
    const SparseVariableVector& getGradient(const VectorDouble& point)
    {
        if(!gradientStructureCreated)
            createGradientStructure();

        for(auto& E : cachedGradient)
            E.second = 0.0;

        for(auto& E : gradientElements)
        {
            if(E.secondElement == nullptr) // variable squared
            {
                *E.firstElement += 2 * E.term->coefficient * point[E.term->firstVariable->getIndex()];
            }
            else
            {
                *E.firstElement += E.term->coefficient * point[E.term->secondVariable->getIndex()];
                *E.secondElement += E.term->coefficient * point[E.term->firstVariable->getIndex()];
            }
        }

        return (cachedGradient);
    }

    // The Hessian does not depend on the point, since the function is quadratic, so it is only calculated once.
    // Invalidated by invalidateProperties(), which is called when a term is added or changed.
    const SparseVariableMatrix& getHessian()
    {
        if(hessianCalculated)
            return (cachedHessian);

        cachedHessian.clear();

        for(auto& T : (*this))
        {
            if(T->coefficient == 0.0)
                continue;

            auto value = (T->firstVariable == T->secondVariable) ? 2 * T->coefficient : T->coefficient;

            // Only the elements above the diagonal are saved, since the Hessian is symmetric
            auto key = (T->firstVariable->getIndex() <= T->secondVariable->getIndex())
                ? std::make_pair(T->firstVariable, T->secondVariable)
                : std::make_pair(T->secondVariable, T->firstVariable);

            auto element = cachedHessian.emplace(key, value);

            if(!element.second)
                element.first->second += value;
        }

        hessianCalculated = true;
        return (cachedHessian);
    }

    // The factorization is skipped if L would have more than maximumFill times as many nonzeros as the lower
    // triangle of the matrix, and more than minimumNonzerosForLDLFillLimit; 0 means no limit
    void performLDLFactorization(double maximumFill = 0.0);

    // Computes the eigenvectors, and the eigenvalues if they are not computed yet
    void computeEigenvectors();
};

class MonomialTerm final : public Term
{
public:
    Variables variables;

    bool isBilinear;
    bool isSquare;
    bool isBinary;

    MonomialTerm()
    {
        isBilinear = false;
        isSquare = false;
        isBinary = false;
    };

    MonomialTerm(double coeff, Variables vars)
    {
        coefficient = coeff;
        variables = vars;

        isBilinear = false;
        isBinary = true;
        isSquare = false;

        for(auto& V : variables)
        {
            if(V->properties.type != E_VariableType::Binary)
            {
                isBinary = false;
                break;
            }
        }
    };

    // Creates a copy of the term, with variables from destinationProblem
    MonomialTerm(const MonomialTerm* term, ProblemPtr destinationProblem);

    inline double calculate(const VectorDouble& point) const override
    {
        double value = coefficient;

        for(auto& V : variables)
        {
            value *= V->calculate(point);
        }

        return value;
    };

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        Interval value(coefficient);

        for(auto& V : variables)
        {
            value *= V->calculate(intervalVector);
        }

        return value;
    }

    inline void takeOwnership(const ProblemPtr& owner) override
    {
        assert(ownerProblem.expired() || (ownerProblem.lock().get() == owner.get()));

#ifndef NDEBUG
        for(auto& VAR : variables)
            assert(VAR->ownerProblem.expired() || (VAR->ownerProblem.lock().get() == owner.get()));
#endif

        ownerProblem = owner;
    }

    inline E_Convexity getConvexity() const override { return E_Convexity::Nonconvex; };

    inline E_Monotonicity getMonotonicity() const override { return E_Monotonicity::Unknown; };
};

using MonomialTermPtr = std::shared_ptr<MonomialTerm>;

inline MonomialKey getMonomialKey(const MonomialTerm& term)
{
    MonomialKey key;
    key.reserve(term.variables.size());

    for(auto& V : term.variables)
        key.push_back(V.get());

    std::sort(key.begin(), key.end());
    return (key);
}

inline std::ostream& operator<<(std::ostream& stream, MonomialTermPtr term)
{
    if(term->coefficient == 1.0)
    {
        stream << " +1.0";
    }
    else if(term->coefficient == -1.0)
    {
        stream << " -1.0";
    }
    else if(term->coefficient == 0.0)
    {
        stream << " +0.0";
    }
    else if(term->coefficient > 0)
    {
        stream << " +" << term->coefficient;
    }
    else
    {
        stream << " " << term->coefficient;
    }

    for(auto& V : term->variables)
    {
        stream << '*' << V->name;
    }

    return stream;
}

// The derivatives of a term c * g_1 * ... * g_n by the product rule, where g_i is a function of one variable, e.g. x
// or x^p, and a variable may be in several factors, as x in x*x*y. The products of the other factors are formed from
// prefix and suffix products, since dividing the value of the term by a factor fails when the factor is zero.
// values, firstDerivatives and secondDerivatives are g_i, g_i' and g_i'' at the point. The vectors are kept between the
// terms of a gradient or Hessian, so that they are not allocated again for every term.
struct ProductTermFactors
{
    Variables variables; // Only used for signomial terms, since a monomial term has the variables itself
    std::vector<double> values;
    std::vector<double> firstDerivatives;
    std::vector<double> secondDerivatives;
    std::vector<double> suffixProducts;

    // The products of the values from factor i onwards, with suffixProducts[numberOfFactors] = 1
    inline void calculateSuffixProducts()
    {
        size_t numberOfFactors = values.size();
        suffixProducts.assign(numberOfFactors + 1, 1.0);

        for(size_t i = numberOfFactors; i > 0; i--)
            suffixProducts[i - 1] = suffixProducts[i] * values[i - 1];
    }
};

inline void addProductTermGradient(
    SparseVariableVector& gradient, double coefficient, const Variables& variables, ProductTermFactors& factors)
{
    const auto& values = factors.values;
    const auto& firstDerivatives = factors.firstDerivatives;
    const auto& suffixProducts = factors.suffixProducts;

    size_t numberOfFactors = values.size();
    factors.calculateSuffixProducts();

    double prefixProduct = coefficient;

    for(size_t i = 0; i < numberOfFactors; i++)
    {
        double value = prefixProduct * firstDerivatives[i] * suffixProducts[i + 1];
        auto element = gradient.emplace(variables[i], value);

        if(!element.second)
            element.first->second += value;

        prefixProduct *= values[i];
    }
}

inline void addHessianElement(
    SparseVariableMatrix& hessian, const VariablePtr& firstVariable, const VariablePtr& secondVariable, double value)
{
    auto variablePair = (firstVariable->getIndex() <= secondVariable->getIndex())
        ? std::make_pair(firstVariable, secondVariable)
        : std::make_pair(secondVariable, firstVariable);

    auto element = hessian.emplace(variablePair, value);

    if(!element.second)
        element.first->second += value;
}

// The Hessian is stored as its upper triangle, so an element outside the diagonal is the derivative with respect to
// both variables once, and a diagonal element is the full second derivative. Two factors of the same variable thus
// add twice their mixed derivative to the diagonal: x*x*y gives 2y.
inline void addProductTermHessian(
    SparseVariableMatrix& hessian, double coefficient, const Variables& variables, ProductTermFactors& factors)
{
    const auto& values = factors.values;
    const auto& firstDerivatives = factors.firstDerivatives;
    const auto& secondDerivatives = factors.secondDerivatives;
    const auto& suffixProducts = factors.suffixProducts;

    size_t numberOfFactors = values.size();
    factors.calculateSuffixProducts();

    double prefixProduct = coefficient;

    for(size_t i = 0; i < numberOfFactors; i++)
    {
        if(secondDerivatives[i] != 0.0)
            addHessianElement(
                hessian, variables[i], variables[i], prefixProduct * secondDerivatives[i] * suffixProducts[i + 1]);

        // The product of the factors between i and j
        double middleProduct = 1.0;

        for(size_t j = i + 1; j < numberOfFactors; j++)
        {
            double value
                = prefixProduct * firstDerivatives[i] * middleProduct * firstDerivatives[j] * suffixProducts[j + 1];

            if(variables[i] == variables[j])
                addHessianElement(hessian, variables[i], variables[i], 2.0 * value);
            else
                addHessianElement(hessian, variables[i], variables[j], value);

            middleProduct *= values[j];
        }

        prefixProduct *= values[i];
    }
}

class MonomialTerms : public Terms<MonomialTermPtr>
{
private:
    void updateConvexity() override
    {
        auto resultConvexity = E_Convexity::Linear;

        for(auto& T : *this)
            resultConvexity = Utilities::combineConvexity(resultConvexity, T->getConvexity());

        convexity = resultConvexity;
    };

public:
    using std::vector<MonomialTermPtr>::operator[];

    using std::vector<MonomialTermPtr>::at;
    using std::vector<MonomialTermPtr>::begin;
    using std::vector<MonomialTermPtr>::clear;
    using std::vector<MonomialTermPtr>::end;
    using std::vector<MonomialTermPtr>::erase;
    using std::vector<MonomialTermPtr>::push_back;
    using std::vector<MonomialTermPtr>::reserve;
    using std::vector<MonomialTermPtr>::resize;
    using std::vector<MonomialTermPtr>::size;

    MonomialTerms() = default;
    explicit MonomialTerms(std::vector<MonomialTermPtr> terms) : Terms<MonomialTermPtr>(std::move(terms)) { };

    void add(MonomialTermPtr term)
    {
        (*this).push_back(term);
        convexity = E_Convexity::NotSet;
        monotonicity = E_Monotonicity::NotSet;
    }

    // The terms are merged with the terms of the same variables, in any order, and a term whose coefficient becomes
    // zero when merged is removed, since a monomial term is nonconvex whatever its coefficient
    void add(const MonomialTerms& terms)
    {
        if(terms.size() == 0)
            return;

        // Adding the terms to themselves would push_back into the container being iterated over, so a copy is added
        if(&terms == this)
        {
            MonomialTerms ownTerms = terms;
            add(ownTerms);
            return;
        }

        // The capacity grows geometrically, as it does in push_back, since reserving the exact size in every call
        // copies all terms each time and makes adding many small sets of terms quadratic
        if(size() + terms.size() > (*this).capacity())
            (*this).reserve(std::max(size() + terms.size(), 2 * (*this).capacity()));

        // The terms are found through a hash map instead of searching all terms for every added term
        std::unordered_map<MonomialKey, size_t, MonomialKeyHash> termIndexes;
        termIndexes.reserve(size() + terms.size());

        for(size_t i = 0; i < size(); i++)
            termIndexes.emplace(getMonomialKey(*(*this)[i]), i);

        bool isMerged = false;

        for(auto& TERM : terms)
        {
            auto [it, isNew] = termIndexes.emplace(getMonomialKey(*TERM), size());

            if(isNew)
            {
                (*this).push_back(TERM);
            }
            else
            {
                (*this)[it->second]->coefficient += TERM->coefficient;
                isMerged = true;
            }
        }

        if(isMerged)
        {
            (*this).erase(std::remove_if((*this).begin(), (*this).end(),
                              [](const MonomialTermPtr& term) { return term->coefficient == 0.0; }),
                (*this).end());
        }

        convexity = E_Convexity::NotSet;
        monotonicity = E_Monotonicity::NotSet;
    }

    SparseVariableVector calculateGradient(const VectorDouble& point) const
    {
        SparseVariableVector gradient;
        addGradient(gradient, point);
        return gradient;
    };

    // Adds the gradient to one with other terms, e.g. of a constraint, instead of to a map of its own
    void addGradient(SparseVariableVector& gradient, const VectorDouble& point) const
    {
        ProductTermFactors factors;

        for(auto& T : (*this))
        {
            if(T->coefficient == 0.0)
                continue;

            calculateFactors(*T, point, factors);
            addProductTermGradient(gradient, T->coefficient, T->variables, factors);
        }
    };

    SparseVariableMatrix calculateHessian(const VectorDouble& point) const
    {
        SparseVariableMatrix hessian;
        addHessian(hessian, point);
        return hessian;
    };

    // Adds the Hessian to one with other terms, e.g. of a constraint, instead of to a map of its own
    void addHessian(SparseVariableMatrix& hessian, const VectorDouble& point) const
    {
        ProductTermFactors factors;

        for(auto& T : (*this))
        {
            if(T->coefficient == 0.0)
                continue;

            calculateFactors(*T, point, factors);
            addProductTermHessian(hessian, T->coefficient, T->variables, factors);
        }
    };

private:
    // The factors of a monomial term are its variables, so their derivatives are one and zero
    static void calculateFactors(const MonomialTerm& term, const VectorDouble& point, ProductTermFactors& factors)
    {
        size_t numberOfFactors = term.variables.size();

        factors.values.clear();

        for(auto& V : term.variables)
            factors.values.push_back(V->calculate(point));

        factors.firstDerivatives.assign(numberOfFactors, 1.0);
        factors.secondDerivatives.assign(numberOfFactors, 0.0);
    }
};

class SignomialElement
{
private:
public:
    VariablePtr variable;
    double power;

    SignomialElement(VariablePtr variable, double power) : variable(variable), power(power) { };

    inline double calculate(const VectorDouble& point) const { return pow(variable->calculate(point), power); }

    // Evaluates base^power over an interval. Shared by both evaluations below
    inline Interval calculatePower(Interval base) const { return (calculateIntervalPower(base, power)); }

    inline Interval calculate(const IntervalVector& intervalVector) const
    {
        return (calculatePower(variable->calculate(intervalVector)));
    }

    inline Interval getBounds() { return (calculatePower(variable->getBound())); }

    inline bool tightenBounds(Interval bound)
    {
        // x^0 is one for every x, so it gives no bound for x. It fixed x to one.
        if(power == 0.0)
            return (false);

        if(power == 1.0)
            return (variable->tightenBounds(bound));

        double intpart;
        bool isInteger = (std::modf(power, &intpart) == 0.0);
        int integerValue = (int)round(intpart);
        bool isEven = (integerValue % 2 == 0);

        if(power < 0.0)
        {
            // A negative power grows without bound as the base approaches zero and tends to zero as the magnitude of
            // the base grows, so the upper end of the value interval bounds the magnitude of the base from below and
            // the lower end bounds it from above. A lower end at or below zero is only attained in the limit and
            // therefore leaves the magnitude unbounded: substituting the smallest allowed base for it, as the guard
            // for evaluating a power does, would fabricate an upper bound.
            if(bound.u() <= 0.0)
                return (false);

            double magnitudeLower = std::pow(bound.u(), 1.0 / power);
            double magnitudeUpper = (bound.l() > 0.0) ? std::pow(bound.l(), 1.0 / power) : SHOT_DBL_MAX;

            // An odd power preserves the sign of the base, so a value interval straddling zero says nothing at all.
            if(isInteger && !isEven)
                return (bound.l() > 0.0 ? variable->tightenBounds(Interval(magnitudeLower, magnitudeUpper)) : false);

            // What remains discards the sign of the base, so which side of zero the variable lies on can only be
            // decided from the bounds it already has, as for an even positive power below.
            if(variable->lowerBound >= 0.0)
                return (variable->tightenBounds(Interval(magnitudeLower, magnitudeUpper)));

            // A non-integer power has no real value for a negative base, but the negative part of the domain cannot
            // be cut away here without also claiming the magnitude bounds for it.
            if(!isInteger)
                return (false);

            if(variable->upperBound <= 0.0)
                return (variable->tightenBounds(Interval(-magnitudeUpper, -magnitudeLower)));

            return (variable->tightenBounds(Interval(-magnitudeUpper, magnitudeUpper)));
        }

        // An odd positive integer power must not be forced non-negative, since it preserves the sign of a negative
        // base.
        bool needsNonNegativeBase = (isInteger && isEven) || !isInteger;

        if(needsNonNegativeBase && bound.l() <= 0.0)
            bound.l() = 0.0;

        Interval interval;

        if(needsNonNegativeBase && bound.u() < 0.0)
            return (false);

        if(isInteger && power > 0)
        {
            // An even power discards the sign of the base, so a bound on the value only restricts the magnitude of
            // the variable and says nothing about which side of zero it lies on. Taking the signed root of the value
            // interval instead would raise the lower bound to zero and cut away every negative base: x^2/z <= y with
            // x in [-5,5], y in [0,1] and z in [1,2] then loses its optimum at x = -sqrt(2).
            if(isEven)
            {
                if(bound.u() < 0.0)
                    return (false);

                double magnitudeUpper = std::pow(bound.u(), 1.0 / power);
                double magnitudeLower = (bound.l() > 0.0) ? std::pow(bound.l(), 1.0 / power) : 0.0;

                // The value bound restricts the magnitude of the variable, and which side of zero it lies on can
                // only be decided from the bounds it already has. A domain straddling zero must keep both branches,
                // since the negative one cannot be excluded by an interval.
                if(variable->lowerBound >= 0.0)
                    return (variable->tightenBounds(Interval(magnitudeLower, magnitudeUpper)));

                if(variable->upperBound <= 0.0)
                    return (variable->tightenBounds(Interval(-magnitudeUpper, -magnitudeLower)));

                return (variable->tightenBounds(Interval(-magnitudeUpper, magnitudeUpper)));
            }

            interval = bound;

            // Signed n-th root -- see the matching comment in getBounds().
            auto nthRoot = [exponent = this->power](double x)
            { return (x < 0.0 ? -std::pow(-x, 1.0 / exponent) : std::pow(x, 1.0 / exponent)); };

            double lower = nthRoot(interval.l());
            double upper = nthRoot(interval.u());

            return (variable->tightenBounds(Interval(std::min(lower, upper), std::max(lower, upper))));
        }

        // A positive noninteger power of a nonnegative base. The roots are calculated directly, since the interval
        // power function takes the logarithm of the bound, and the lower bound must not be moved away from zero:
        // moving it to 1e-5 cut off small bases, e.g., x >= 0.0088 for x^2.435 (waternd_shamir).
        return (variable->tightenBounds(Interval(std::pow(bound.l(), 1.0 / power),
            (bound.u() >= SHOT_DBL_MAX) ? SHOT_DBL_MAX : std::pow(bound.u(), 1.0 / power))));
    }
};

using SignomialElementPtr = std::shared_ptr<SignomialElement>;
using SignomialElements = std::vector<SignomialElementPtr>;

inline std::ostream& operator<<(std::ostream& stream, SignomialElementPtr element)
{
    if(element->power == 1.0)
        stream << element->variable->name;
    else if(element->power > 0.0)
        stream << element->variable->name << '^' << element->power;
    else
        stream << element->variable->name << "^(" << element->power << ')';

    return stream;
}

class SignomialTerm final : public Term
{
public:
    SignomialElements elements;

    SignomialTerm() = default;

    SignomialTerm(double coeff, SignomialElements elems)
    {
        coefficient = coeff;
        elements = elems;
    };

    // Creates a copy of the term, with variables from destinationProblem
    SignomialTerm(const SignomialTerm* term, ProblemPtr destinationProblem);

    inline double calculate(const VectorDouble& point) const override
    {
        double value = coefficient;

        for(auto& E : elements)
        {
            value *= E->calculate(point);
        }

        return value;
    };

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        Interval value(coefficient);

        for(auto& E : elements)
        {
            value *= E->calculate(intervalVector);
        }

        return value;
    }

    inline void takeOwnership(const ProblemPtr& owner) override
    {
        assert(ownerProblem.expired() || (ownerProblem.lock().get() == owner.get()));

#ifndef NDEBUG
        for(auto& E : elements)
            assert(E->variable->ownerProblem.expired() || (E->variable->ownerProblem.lock().get() == owner.get()));
#endif

        ownerProblem = owner;
    }

    inline E_Convexity getConvexity() const override
    {
        size_t numberPositivePowers = 0;
        double sumPowers = 0.0;
        bool allVariablesNonNegative = true;
        bool allVariablesNegative = true;

        for(auto& E : elements)
        {
            if(E->power > 0)
            {
                numberPositivePowers++;
            }

            sumPowers += E->power;

            // A base raised to an even positive integer power discards the sign of the variable, so the term has the
            // same value as the one where the variable is replaced by its absolute value. That term is nondecreasing
            // in the replaced variable, since the power is positive, so composing it with the absolute value keeps it
            // convex, and the rules for the non-negative orthant hold although the variable can be negative. The
            // power must be positive: an even negative power, e.g. x^-2, is not defined in zero, and the rules would
            // then be used over a domain the term is not even continuous on.
            bool signDiscardedByPower = false;

            if(double intpart; E->power > 0.0 && std::modf(E->power, &intpart) == 0.0)
                signDiscardedByPower = (((int)round(intpart)) % 2 == 0);

            if(E->variable->lowerBound < 0.0 && !signDiscardedByPower)
                allVariablesNonNegative = false;

            if(E->variable->upperBound >= 0.0)
                allVariablesNegative = false;
        }

        if(elements.size() == 1 && sumPowers == 1.0)
            return (E_Convexity::Linear);

        // The rules below are the standard results for a monomial on the non-negative orthant and do not hold
        // elsewhere: 1/x for example is convex for x > 0 but concave for x < 0, so a sum of such terms over a
        // negative domain describes a nonconvex feasible set. A domain reaching zero is still fine, since the
        // term keeps its curvature wherever it is defined.
        if(!allVariablesNonNegative)
        {
            // A single variable raised to an integer power is still tractable on a wholly negative domain,
            // where it is convex for an even power and concave for an odd one.
            if(elements.size() == 1 && allVariablesNegative)
            {
                double intpart;

                if(std::modf(elements[0]->power, &intpart) == 0.0)
                {
                    bool isEven = (((int)round(intpart)) % 2 == 0);

                    if(coefficient > 0)
                        return (isEven ? E_Convexity::Convex : E_Convexity::Concave);

                    if(coefficient < 0)
                        return (isEven ? E_Convexity::Concave : E_Convexity::Convex);
                }
            }

            // An even positive integer power is convex over any domain, one containing zero included.
            if(elements.size() == 1 && elements[0]->power > 0.0)
            {
                double intpart;

                if(std::modf(elements[0]->power, &intpart) == 0.0 && (((int)round(intpart)) % 2 == 0))
                {
                    if(coefficient > 0)
                        return (E_Convexity::Convex);

                    if(coefficient < 0)
                        return (E_Convexity::Concave);
                }
            }

            return (E_Convexity::Nonconvex);
        }

        if(coefficient > 0)
        {
            // The bound is inclusive: with a single positive power, a power sum of exactly one gives the
            // quadratic-over-linear family (x^2/z, x^3/y^2, ...), whose Hessian is positive semidefinite with a
            // determinant of zero. These are convex, and x^2/z <= y is the standard rotated second order cone.
            if(numberPositivePowers == 1 && sumPowers >= 1.0)
                return (E_Convexity::Convex);

            if(elements.size() == 1 && sumPowers > 0.0 && sumPowers < 1.0)
                return (E_Convexity::Concave);

            if(numberPositivePowers == 0)
                return (E_Convexity::Convex);

            return (E_Convexity::Nonconvex);
        }
        else if(coefficient < 0)
        {
            if(numberPositivePowers == 1 && sumPowers >= 1.0)
                return (E_Convexity::Concave);

            if(numberPositivePowers == elements.size() && sumPowers > 0.0 && sumPowers <= 1.0)
                return (E_Convexity::Convex);

            if(numberPositivePowers == 0)
                return (E_Convexity::Concave);
        }

        return E_Convexity::Nonconvex;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        size_t numberPositivePowers = 0;
        double sumPowers = 0.0;

        if(coefficient == 0.0)
            return (E_Monotonicity::Constant);

        for(auto& E : elements)
        {
            if(E->power > 0)
            {
                numberPositivePowers++;
            }

            sumPowers += E->power;
        }

        if(coefficient > 0)
        {
            if(elements.size() == 1 && sumPowers == 0.0)
                return (E_Monotonicity::Constant);

            if(elements.size() == 1 && sumPowers > 0.0)
                return (E_Monotonicity::Nondecreasing);

            if(elements.size() == 1 && sumPowers < 0.0)
                return (E_Monotonicity::Nonincreasing);

            if(numberPositivePowers == 0)
            {
                return (E_Monotonicity::Nonincreasing);
            }

            if(numberPositivePowers == elements.size())
            {
                return (E_Monotonicity::Nondecreasing);
            }
        }
        else if(coefficient < 0)
        {
            if(elements.size() == 1 && sumPowers == 0.0)
                return (E_Monotonicity::Constant);

            if(elements.size() == 1 && sumPowers > 0.0)
                return (E_Monotonicity::Nonincreasing);

            if(elements.size() == 1 && sumPowers < 0.0)
                return (E_Monotonicity::Nondecreasing);

            if(numberPositivePowers == 0)
            {
                return (E_Monotonicity::Nondecreasing);
            }

            if(numberPositivePowers == elements.size())
            {
                return (E_Monotonicity::Nonincreasing);
            }
        }

        return E_Monotonicity::Unknown;
    };
};

using SignomialTermPtr = std::shared_ptr<SignomialTerm>;

// The powers of the same variable are added, and a variable with the power zero is left out, so that e.g.
// x^0.5*y*x^0.5 has the same key as x*y
inline SignomialKey getSignomialKey(const SignomialTerm& term)
{
    SignomialKey key;
    key.reserve(term.elements.size());

    for(auto& E : term.elements)
        key.emplace_back(E->variable.get(), E->power);

    std::sort(key.begin(), key.end());

    size_t numberOfElements = 0;

    for(size_t i = 0; i < key.size(); i++)
    {
        if(numberOfElements > 0 && key[numberOfElements - 1].first == key[i].first)
            key[numberOfElements - 1].second += key[i].second;
        else
            key[numberOfElements++] = key[i];
    }

    key.resize(numberOfElements);
    key.erase(
        std::remove_if(key.begin(), key.end(), [](const auto& element) { return (element.second == 0.0); }), key.end());

    return (key);
}

inline std::ostream& operator<<(std::ostream& stream, SignomialTermPtr term)
{
    if(term->coefficient == 1.0)
    {
        stream << " +1";
    }
    else if(term->coefficient == -1.0)
    {
        stream << " -1";
    }
    else if(term->coefficient == 0.0)
    {
        stream << " +0";
    }
    else if(term->coefficient > 0)
    {
        stream << " +" << term->coefficient;
    }
    else
    {
        stream << " " << term->coefficient;
    }

    for(auto& E : term->elements)
    {
        stream << '*' << E;
    }

    return stream;
}

class SignomialTerms : public Terms<SignomialTermPtr>
{
private:
    void updateConvexity() override
    {
        auto resultConvexity = E_Convexity::Linear;

        for(auto& T : *this)
            resultConvexity = Utilities::combineConvexity(resultConvexity, T->getConvexity());

        convexity = resultConvexity;
    };

public:
    using std::vector<SignomialTermPtr>::operator[];

    using std::vector<SignomialTermPtr>::at;
    using std::vector<SignomialTermPtr>::begin;
    using std::vector<SignomialTermPtr>::clear;
    using std::vector<SignomialTermPtr>::end;
    using std::vector<SignomialTermPtr>::erase;
    using std::vector<SignomialTermPtr>::push_back;
    using std::vector<SignomialTermPtr>::reserve;
    using std::vector<SignomialTermPtr>::resize;
    using std::vector<SignomialTermPtr>::size;

    SignomialTerms() = default;
    explicit SignomialTerms(std::vector<SignomialTermPtr> terms) : Terms<SignomialTermPtr>(std::move(terms)) { };

    void add(SignomialTermPtr term)
    {
        (*this).push_back(term);
        convexity = E_Convexity::NotSet;
        monotonicity = E_Monotonicity::NotSet;
    }

    // The terms are merged with the terms of the same variables and powers, in any order, and a term whose
    // coefficient becomes zero when merged is removed
    void add(const SignomialTerms& terms)
    {
        if(terms.size() == 0)
            return;

        // Adding the terms to themselves would push_back into the container being iterated over, so a copy is added
        if(&terms == this)
        {
            SignomialTerms ownTerms = terms;
            add(ownTerms);
            return;
        }

        // The capacity grows geometrically, as it does in push_back, since reserving the exact size in every call
        // copies all terms each time and makes adding many small sets of terms quadratic
        if(size() + terms.size() > (*this).capacity())
            (*this).reserve(std::max(size() + terms.size(), 2 * (*this).capacity()));

        // The terms are found through a hash map instead of searching all terms for every added term
        std::unordered_map<SignomialKey, size_t, SignomialKeyHash> termIndexes;
        termIndexes.reserve(size() + terms.size());

        for(size_t i = 0; i < size(); i++)
            termIndexes.emplace(getSignomialKey(*(*this)[i]), i);

        bool isMerged = false;

        for(auto& TERM : terms)
        {
            auto [it, isNew] = termIndexes.emplace(getSignomialKey(*TERM), size());

            if(isNew)
            {
                (*this).push_back(TERM);
            }
            else
            {
                (*this)[it->second]->coefficient += TERM->coefficient;
                isMerged = true;
            }
        }

        if(isMerged)
        {
            (*this).erase(std::remove_if((*this).begin(), (*this).end(),
                              [](const SignomialTermPtr& term) { return term->coefficient == 0.0; }),
                (*this).end());
        }

        convexity = E_Convexity::NotSet;
        monotonicity = E_Monotonicity::NotSet;
    }

    inline SparseVariableVector calculateGradient(const VectorDouble& point) const
    {
        SparseVariableVector gradient;
        addGradient(gradient, point);
        return gradient;
    };

    // Adds the gradient to one with other terms, e.g. of a constraint, instead of to a map of its own
    void addGradient(SparseVariableVector& gradient, const VectorDouble& point) const
    {
        ProductTermFactors factors;

        for(auto& T : (*this))
        {
            if(T->coefficient == 0.0)
                continue;

            calculateFactors(*T, point, factors, false);
            addProductTermGradient(gradient, T->coefficient, factors.variables, factors);
        }
    };

    SparseVariableMatrix calculateHessian(const VectorDouble& point) const
    {
        SparseVariableMatrix hessian;
        addHessian(hessian, point);
        return hessian;
    };

    // Adds the Hessian to one with other terms, e.g. of a constraint, instead of to a map of its own
    void addHessian(SparseVariableMatrix& hessian, const VectorDouble& point) const
    {
        ProductTermFactors factors;

        for(auto& T : (*this))
        {
            if(T->coefficient == 0.0)
                continue;

            calculateFactors(*T, point, factors, true);
            addProductTermHessian(hessian, T->coefficient, factors.variables, factors);
        }
    };

private:
    // The factors x^p of a term, with their first and second derivatives. The powers one and two are calculated
    // without pow, so that e.g. x^2 has the second derivative 2 also at x = 0.
    static void calculateFactors(
        const SignomialTerm& term, const VectorDouble& point, ProductTermFactors& factors, bool withSecondDerivatives)
    {
        auto& variables = factors.variables;
        auto& values = factors.values;
        auto& firstDerivatives = factors.firstDerivatives;
        auto* secondDerivatives = withSecondDerivatives ? &factors.secondDerivatives : nullptr;

        variables.clear();
        values.clear();
        firstDerivatives.clear();
        factors.secondDerivatives.clear();

        for(auto& E : term.elements)
        {
            double x = E->variable->calculate(point);
            double power = E->power;

            variables.push_back(E->variable);

            if(power == 1.0)
            {
                values.push_back(x);
                firstDerivatives.push_back(1.0);

                if(secondDerivatives)
                    secondDerivatives->push_back(0.0);
            }
            else if(power == 2.0)
            {
                values.push_back(x * x);
                firstDerivatives.push_back(2.0 * x);

                if(secondDerivatives)
                    secondDerivatives->push_back(2.0);
            }
            else
            {
                values.push_back(std::pow(x, power));
                firstDerivatives.push_back(power * std::pow(x, power - 1.0));

                if(secondDerivatives)
                    secondDerivatives->push_back(power * (power - 1.0) * std::pow(x, power - 2.0));
            }
        }
    }
};

inline std::ostream& operator<<(std::ostream& stream, const LinearTerms& terms)
{
    if(terms.size() == 0)
        return stream;

    stream << ' ' << terms.at(0);

    for(size_t i = 1; i < terms.size(); i++)
    {
        stream << terms.at(i);
    }

    return stream;
}

inline std::ostream& operator<<(std::ostream& stream, const QuadraticTerms& terms)
{
    if(terms.size() == 0)
        return stream;

    stream << terms.at(0);

    for(size_t i = 1; i < terms.size(); i++)
    {
        stream << terms.at(i);
    }

    return stream;
}

inline std::ostream& operator<<(std::ostream& stream, const MonomialTerms& terms)
{
    if(terms.size() == 0)
        return stream;

    stream << terms.at(0);

    for(size_t i = 1; i < terms.size(); i++)
    {
        stream << terms.at(i);
    }

    return stream;
}

inline std::ostream& operator<<(std::ostream& stream, const SignomialTerms& terms)
{
    if(terms.size() == 0)
        return stream;

    stream << terms.at(0);

    for(size_t i = 1; i < terms.size(); i++)
    {
        stream << terms.at(i);
    }

    return stream;
}
} // namespace SHOT
