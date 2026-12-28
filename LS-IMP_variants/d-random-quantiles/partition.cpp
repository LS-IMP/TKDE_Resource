#include "partition.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <stdexcept>

PartitionBound PartitionBound::from_median(const Split& s, bool lower, bool integral,
                                          double original_lower, double original_upper) {
    double value = s.median;
    if (integral) value = lower ? std::ceil(value) : std::floor(value);
    if ((lower && value <= original_lower) || (!lower && value >= original_upper)) return {};
    return {s.variable, lower, value};
}

bool PartitionBound::operator==(const PartitionBound& other) const {
    return variable == other.variable && lower == other.lower && value == other.value;
}

bool PartitionBound::accepts(const std::vector<double>& assignment, std::size_t dimension) const {
    return assignment.size() == dimension && (variable < 0 ||
           (lower ? assignment.at(variable) >= value : assignment.at(variable) <= value));
}

std::vector<int> match_partitions(const std::vector<PartitionBound>& previous,
                                  const std::vector<PartitionBound>& targets) {
    if (previous.size() != targets.size()) throw std::logic_error("partition count mismatch");
    std::vector<int> assigned(previous.size(), -1);
    std::vector<bool> used(targets.size(), false);
    auto assign = [&](auto acceptable) {
        for (std::size_t w = 0; w < previous.size(); ++w) {
            if (assigned[w] >= 0) continue;
            for (std::size_t j = 0; j < targets.size(); ++j) {
                if (used[j] || !acceptable(previous[w], targets[j])) continue;
                assigned[w] = j;
                used[j] = true;
                break;
            }
        }
    };
    assign([](const auto& a, const auto& b) { return a == b; });
    assign([](const auto& a, const auto& b) { return a.variable == b.variable && a.lower == b.lower; });
    assign([](const auto&, const auto&) { return true; });
    return assigned;
}

PaperPool::PaperPool(std::size_t capacity)
    : capacity_(capacity), distances_(capacity, std::vector<double>(capacity)),
      totals_(capacity) {
    if (capacity < 2) throw std::invalid_argument("pool size must be at least two");
    entries_.reserve(capacity);
}

PaperPool::Entry PaperPool::make_entry(double loss, const std::vector<double>& values) {
    Entry entry{loss, values, {}};
    for (std::size_t i = 0; i < values.size(); ++i)
        if (values[i] != 0) entry.nonzero.emplace_back(i, values[i]);
    return entry;
}

double PaperPool::distance(const Entry& left, const Entry& right) {
    // Equation (25). Terms at coordinates zero in both vectors vanish.
    auto a = left.nonzero.begin();
    auto b = right.nonzero.begin();
    double total = 0;
    while (a != left.nonzero.end() || b != right.nonzero.end()) {
        double x = 0, y = 0;
        if (b == right.nonzero.end() || (a != left.nonzero.end() && a->first < b->first))
            x = (a++)->second;
        else if (a == left.nonzero.end() || b->first < a->first)
            y = (b++)->second;
        else {
            x = (a++)->second;
            y = (b++)->second;
        }
        total += std::abs(x - y) / std::max({x, y, 1.0});
    }
    return total / left.values.size();
}

bool PaperPool::admit(double loss, const std::vector<double>& values) {
    if (values.empty() || !std::isfinite(loss)) return false;
    const std::size_t n = entries_.size();
    for (const auto& entry : entries_) {
        if (entry.values.size() != values.size()) throw std::logic_error("inconsistent pool dimensions");
        if (entry.loss == loss && entry.values == values) return false;
    }

    auto candidate = make_entry(loss, values);
    std::vector<double> d(n);
    for (std::size_t i = 0; i < n; ++i) d[i] = distance(entries_[i], candidate);
    std::size_t slot = n;
    if (n == capacity_) {
        // Compare candidates on the same pool of k+1, using equal ranks for ties.
        // The common divisor in the average distance is the same for every entry.
        std::vector<double> losses, diversity;
        for (std::size_t i = 0; i < n; ++i) {
            losses.push_back(entries_[i].loss);
            diversity.push_back(totals_[i] + d[i]);
        }
        losses.push_back(loss);
        diversity.push_back(std::accumulate(d.begin(), d.end(), 0.0));
        auto rank = [&](std::size_t i) {
            int score = 0;
            for (std::size_t j = 0; j <= n; ++j) {
                score += losses[j] < losses[i];
                score += diversity[j] > diversity[i] + 1e-12;
            }
            return score; // smaller is better in both ranks
        };
        int worst = rank(n);
        for (std::size_t i = 0; i < n; ++i) {
            const int score = rank(i);
            if (score > worst) { worst = score; slot = i; }
        }
        if (slot == n) return false;
        entries_[slot] = std::move(candidate);
    } else {
        entries_.push_back(std::move(candidate));
    }
    double total = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (i == slot) continue;
        totals_[i] += d[i] - distances_[i][slot];
        distances_[i][slot] = distances_[slot][i] = d[i];
        total += d[i];
    }
    totals_[slot] = total;
    ++accepted_;
    return true;
}

std::vector<Split> PaperPool::partition(std::size_t count, bool random_variables,
                                        bool random_quantiles, std::uint32_t instance_seed) const {
    if (entries_.empty()) return {};
    const auto dimensions = entries_.front().values.size();
    count = std::min(dimensions, count);
    std::vector<int> indices(dimensions);
    std::iota(indices.begin(), indices.end(), 0);
    const auto generation = static_cast<std::uint32_t>(accepted_);
    if (random_variables) {
        std::seed_seq seed{instance_seed, generation, 1u};
        std::mt19937 rng(seed);
        // Partial Fisher-Yates samples decision variables uniformly without replacement.
        for (std::size_t j = 0; j < count; ++j) {
            const auto draw = std::uniform_int_distribution<std::size_t>(j, dimensions - 1)(rng);
            std::swap(indices[j], indices[draw]);
        }
    } else {
        const double k = entries_.size();
        std::vector<double> sum(dimensions), squares(dimensions), nonzero(dimensions);
        for (const auto& entry : entries_) {
            for (auto [i, x] : entry.nonzero) {
                sum[i] += x;
                squares[i] += x*x;
                ++nonzero[i];
            }
        }
        std::vector<double> scores(dimensions);
        for (std::size_t i = 0; i < dimensions; ++i) {
            const double mean = sum[i] / k;
            scores[i] = (nonzero[i] / k) * std::max(0.0, squares[i] / k - mean*mean);
        }
        std::partial_sort(indices.begin(), indices.begin()+count, indices.end(), [&](int a, int b) {
            if (scores[a] == scores[b]) return a < b;
            return scores[a] > scores[b];
        });
    }
    std::seed_seq cut_seed{instance_seed, generation, 2u};
    std::mt19937 cut_rng(cut_seed);
    std::uniform_real_distribution<double> quantile(0.25, 0.75);
    std::vector<Split> result;
    std::vector<double> column(entries_.size());
    for (std::size_t j = 0; j < count; ++j) {
        const int i = indices[j];
        for (std::size_t s = 0; s < entries_.size(); ++s) column[s] = entries_[s].values[i];
        std::sort(column.begin(), column.end());
        const auto n = column.size();
        if (random_quantiles) {
            const double q = quantile(cut_rng);
            const double position = q * (n - 1);
            const auto low = static_cast<std::size_t>(std::floor(position));
            const auto high = static_cast<std::size_t>(std::ceil(position));
            const double cut = column[low] + (position - low) * (column[high] - column[low]);
            result.push_back({i, cut, q});
        } else {
            result.push_back({i, (column[(n-1)/2] + column[n/2])/2});
        }
    }
    return result;
}

std::vector<double> PaperPool::restart(const std::vector<double>& current, int variable,
                                       double lower, double upper) const {
    if (entries_.empty()) return {};
    const auto point = make_entry(0, current);
    double largest = -1;
    const Entry* best = nullptr;
    for (const auto& entry : entries_) {
        if (entry.values.size() != current.size()) continue;
        if (variable >= 0 && (entry.values[variable] < lower || entry.values[variable] > upper)) continue;
        const auto d = distance(point, entry);
        if (d > largest) { best = &entry; largest = d; }
    }
    if (best) return best->values;
    return {};
}
