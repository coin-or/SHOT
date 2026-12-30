/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "Structs.h"

// The sparse variable containers are declared together with the comparator that orders them on the variable
// index, so that they are not redeclared here with the default one ordering on the pointer address
#include "Model/Variables.h"

namespace SHOT::Utilities
{

using PairString = std::pair<std::string, std::string>;
using PairDouble = std::pair<double, double>;
using VectorString = std::vector<std::string>;
using VectorDouble = std::vector<double>;
using VectorInteger = std::vector<int>;

void saveVariablePointVectorToFile(
    const VectorDouble& point, const VectorString& variables, const std::string& fileName);

void displayVector(const VectorDouble& point);
void displayVector(const VectorDouble& point1, const VectorDouble& point2);
void displayVector(const VectorDouble& point1, const VectorDouble& point2, const VectorDouble& point3);
void displayVector(const VectorInteger& point);
void displayVector(const VectorString& point);
void displayVector(const VectorInteger& point1, const VectorInteger& point2);
void displayVector(const VectorInteger& point1, const VectorDouble& point2);

void displayVector(const std::vector<VectorDouble>& points);
void displayVector(const std::vector<VectorInteger>& points);
void displayVector(const std::vector<VectorString>& points);

void displayDifferencesInVector(const VectorDouble& point1, const VectorDouble& point2, double tol);

double L2Norm(const VectorDouble& ptA, const VectorDouble& ptB);
VectorDouble L2Norms(const std::vector<VectorDouble>& ptsA, const VectorDouble& ptB);
VectorDouble calculateCenterPoint(const std::vector<VectorDouble>& pts);

// The point (1 - fraction) * fromPoint + fraction * toPoint, i.e. fromPoint for the fraction zero and toPoint
// for the fraction one
VectorDouble getPointOnSegment(const VectorDouble& fromPoint, const VectorDouble& toPoint, double fraction);

// The center of the box given by the bounds, where a bound larger in magnitude than maxMagnitude is replaced by
// it. A variable that is unbounded in the problem has been given an artificial bound of e.g. 1e20, and the center
// of that box is of no use, so the center is kept where the values of the problem are.
VectorDouble calculateBoxCenterPoint(
    const VectorDouble& lowerBounds, const VectorDouble& upperBounds, double maxMagnitude = 1.0e4);

int numDifferentRoundedSelectedElements(
    const VectorDouble& firstPt, const VectorDouble& secondPt, const VectorInteger& indexes);
bool isDifferentRoundedSelectedElements(
    const VectorDouble& firstPt, const VectorDouble& secondPt, const VectorInteger& indexes);

bool isDifferentSelectedElements(
    const VectorDouble& firstPt, const VectorDouble& secondPt, const VectorInteger& indexes);

bool isDifferent(const VectorDouble& firstPt, const VectorDouble& secondPt);

std::string toStringFormat(
    const double value, const std::string& format, const bool useInfinitySymbol, const std::string infLabel = "inf.");
std::string toStringFormat(const double value, const std::string& format);
std::string toString(const double value);

double getJulianFractionalDate();

bool DllExport writeStringToFile(const std::string& fileName, const std::string& str);

std::string getFileAsString(const std::string& fileName);

VectorString getLinesInFile(const std::string& fileName);

/*
 * Generic implementation to erase elements by value
 * It iterates over all the elements and for every element it matches
 * the value with the passed value, if it matches then it will delete
 * that entry and move to next.
 * From: https://thispointer.com/
 */
template <typename K, typename V, typename C> inline void erase_if(std::map<K, V, C>& mapOfElement, V value)
{
    auto it = mapOfElement.begin();
    // Iterate through the map
    while(it != mapOfElement.end())
    {
        // Check if value of this entry matches with given value
        if(it->second == value)
        {
            // Erase the current element, erase() will return the
            // next iterator. So, don't need to increment
            it = mapOfElement.erase(it);
        }
        else
        {
            // Go to next entry in map
            it++;
        }
    }
}

// Returns a fixed pseudorandom number in [low, high) for the given index in the given stream. The value depends
// only on the arguments, so that every hash built from these coefficients is the same in every run, and in every
// solver instance, regardless of how many coefficients have been requested before.
double fixedPseudoRandomNumber(size_t index, size_t stream, double low, double high);

template <typename T> double calculateHash(std::vector<T> const& point);

// Two hashes of a point, where each value is mapped into (-1, 1) before it is hashed, so that a variable of large
// magnitude does not dominate them. Otherwise a difference in a variable of small magnitude, e.g. a binary one, is
// lost next to it and two points differing only in such variables are taken for the same point. Two hashes are
// used because two different points can match in one of them.
template <typename T> std::pair<double, double> calculateHashes(std::vector<T> const& point);

// Whether two points hashed with calculateHashes are the same point. The hashes of the same point only differ by
// rounding errors, which are relative to the magnitude of the hash, while two different points differ by much
// more than that.
bool haveSameHashes(const PairDouble& first, const PairDouble& second);

bool isAlmostEqual(double x, double y, const double epsilon);

bool isAlmostZero(double x, const double epsilon = std::numeric_limits<double>::epsilon());

bool isInteger(double value);
std::string trim(std::string& str);

// Adds the elements of the source into the target, moving the elements whose variables are not already in it. Used
// instead of the combine functions below when the target is not needed afterwards, since they copy both arguments
// into a new map.
void addSparseVariableVector(SparseVariableVector& target, SparseVariableVector&& source);

// Adds the elements of a source that is kept, e.g. a cached gradient
void addSparseVariableVector(SparseVariableVector& target, const SparseVariableVector& source);

void addSparseVariableMatrix(SparseVariableMatrix& target, SparseVariableMatrix&& source);

SparseVariableVector combineSparseVariableVectors(
    const SparseVariableVector& first, const SparseVariableVector& second);

SparseVariableVector combineSparseVariableVectors(
    const SparseVariableVector& first, const SparseVariableVector& second, const SparseVariableVector& third);

SparseVariableMatrix combineSparseVariableMatrices(
    const SparseVariableMatrix& first, const SparseVariableMatrix& second);

SparseVariableMatrix combineSparseVariableMatrices(
    const SparseVariableMatrix& first, const SparseVariableMatrix& second, const SparseVariableMatrix& third);

E_Convexity combineConvexity(const E_Convexity first, const E_Convexity second);

// The convexity of -f(x) given that of f(x)
E_Convexity negateConvexity(const E_Convexity convexity);

E_Monotonicity combineMonotonicity(const E_Monotonicity first, const E_Monotonicity second);

std::vector<std::string> splitStringByCharacter(const std::string& source, char character);

// Parses the value of a boolean option: true or false in any case, or 1 or 0. Returns no value otherwise.
std::optional<bool> DllExport parseBoolean(const std::string& value);

// Splits a string of options separated by whitespace, e.g., "KEY=VALUE KEY=\"VALUE WITH SPACES\"". Whitespace inside
// single or double quotes is kept and the quotes are removed.
VectorString DllExport splitOptionsString(const std::string& options);

// Creates a unique directory in the specified folder (or system temporary folder if folder is an empty string).
// Returns an empty string if the directory could not be created.
std::string createTemporaryDirectory(std::string filePrefix, std::string folder = "");

// The local time in the extended ISO 8601 format with milliseconds and the offset from UTC, e.g.,
// 2026-12-19T16:02:03.712+02:00
std::string getCurrentTimeISO8601();

// The name of the source problem of the fixed-integer NLP problems in the output, e.g., original
std::string getProblemSourceDescription(ES_PrimalNLPProblemSource source);
} // namespace SHOT::Utilities