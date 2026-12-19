/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2018, isys vision.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of isys vision nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: Hugo Laloge */

#include <benchmark/benchmark.h>
#include <moveit/collision_detection/collision_matrix.hpp>

#include <random>
#include <string>
#include <vector>

namespace
{
namespace AllowedCollision = collision_detection::AllowedCollision;
using collision_detection::AllowedCollisionMatrix;

constexpr std::size_t MATRIX_SIZE = 32;    // 32 names -> 32 x 32 entries
constexpr std::size_t NUM_QUERIES = 4096;  // random pairs cycled through per benchmark

std::vector<std::string> makeNames(std::size_t n)
{
  std::vector<std::string> names;
  names.reserve(n);
  for (std::size_t i = 0; i < n; ++i)
    names.push_back("panda_link" + std::to_string(i) + "_collision");
  return names;
}

// Every pair of names has an entry; roughly a third are ALWAYS, the rest NEVER.
AllowedCollisionMatrix makeMatrix(const std::vector<std::string>& names)
{
  AllowedCollisionMatrix acm;
  for (std::size_t i = 0; i < names.size(); ++i)
  {
    for (std::size_t j = i; j < names.size(); ++j)
      acm.setEntry(names[i], names[j], (i + j) % 3 == 0);
  }
  return acm;
}

std::vector<std::pair<std::size_t, std::size_t>> makeQueries(std::size_t n_names)
{
  std::mt19937 gen(42);
  std::uniform_int_distribution<std::size_t> dist(0, n_names - 1);
  std::vector<std::pair<std::size_t, std::size_t>> q;
  q.reserve(NUM_QUERIES);
  for (std::size_t i = 0; i < NUM_QUERIES; ++i)
    q.emplace_back(dist(gen), dist(gen));
  return q;
}

// Pair present in the matrix.
void acmGetAllowedCollisionHit(benchmark::State& state)
{
  const auto names = makeNames(MATRIX_SIZE);
  const auto acm = makeMatrix(names);
  const auto queries = makeQueries(names.size());
  std::size_t k = 0;
  AllowedCollision::Type type;
  for (auto _ : state)
  {
    const auto& q = queries[k++ % queries.size()];
    benchmark::DoNotOptimize(acm.getAllowedCollision(names[q.first], names[q.second], type));
    benchmark::DoNotOptimize(type);
  }
  state.SetItemsProcessed(state.iterations());
}
BENCHMARK(acmGetAllowedCollisionHit);

// First name not in the matrix (e.g. a world object): fails after the outer lookup.
void acmGetAllowedCollisionMissOuter(benchmark::State& state)
{
  const auto names = makeNames(MATRIX_SIZE);
  const auto acm = makeMatrix(names);
  const auto queries = makeQueries(names.size());
  const std::string unknown = "world_object_not_in_matrix";
  std::size_t k = 0;
  AllowedCollision::Type type;
  for (auto _ : state)
  {
    const auto& q = queries[k++ % queries.size()];
    benchmark::DoNotOptimize(acm.getAllowedCollision(unknown, names[q.second], type));
  }
  state.SetItemsProcessed(state.iterations());
}
BENCHMARK(acmGetAllowedCollisionMissOuter);

// First name present, second not: fails after the inner lookup.
void acmGetAllowedCollisionMissInner(benchmark::State& state)
{
  const auto names = makeNames(MATRIX_SIZE);
  const auto acm = makeMatrix(names);
  const auto queries = makeQueries(names.size());
  const std::string unknown = "world_object_not_in_matrix";
  std::size_t k = 0;
  AllowedCollision::Type type;
  for (auto _ : state)
  {
    const auto& q = queries[k++ % queries.size()];
    benchmark::DoNotOptimize(acm.getAllowedCollision(names[q.first], unknown, type));
  }
  state.SetItemsProcessed(state.iterations());
}
BENCHMARK(acmGetAllowedCollisionMissInner);

void acmGetEntry(benchmark::State& state)
{
  const auto names = makeNames(MATRIX_SIZE);
  const auto acm = makeMatrix(names);
  const auto queries = makeQueries(names.size());
  std::size_t k = 0;
  AllowedCollision::Type type;
  for (auto _ : state)
  {
    const auto& q = queries[k++ % queries.size()];
    benchmark::DoNotOptimize(acm.getEntry(names[q.first], names[q.second], type));
  }
  state.SetItemsProcessed(state.iterations());
}
BENCHMARK(acmGetEntry);

void acmBuild(benchmark::State& state)
{
  const auto names = makeNames(MATRIX_SIZE);
  for (auto _ : state)
  {
    auto acm = makeMatrix(names);
    benchmark::DoNotOptimize(acm);
  }
}
BENCHMARK(acmBuild);

void acmGetAllEntryNames(benchmark::State& state)
{
  const auto names = makeNames(MATRIX_SIZE);
  const auto acm = makeMatrix(names);
  std::vector<std::string> out;
  for (auto _ : state)
  {
    acm.getAllEntryNames(out);
    benchmark::DoNotOptimize(out);
  }
}
BENCHMARK(acmGetAllEntryNames);

}  // namespace
