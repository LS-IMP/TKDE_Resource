#pragma once
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

struct Split {
    int variable;
    double median;
    double quantile = 0.5;
};

// A redundant bound is the original, unrestricted subproblem (variable == -1).
struct PartitionBound {
    int variable = -1;
    bool lower = false;
    double value = 0;
    static PartitionBound from_median(const Split& s, bool lower, bool integral,
                                      double original_lower, double original_upper);
    bool operator==(const PartitionBound& other) const;
    bool accepts(const std::vector<double>& assignment, std::size_t dimension) const;
};

// Each physical worker gets one of the new targets. Equal effective domains are
// matched first, even when the variable ranking changed or a bound is redundant.
std::vector<int> match_partitions(const std::vector<PartitionBound>& previous,
                                  const std::vector<PartitionBound>& targets);

// All operations are serialized by the master's pool mutex.
class PaperPool {
public:
    explicit PaperPool(std::size_t capacity);
    bool admit(double loss, const std::vector<double>& values);
    std::vector<Split> partition(std::size_t count, bool random_variables = false,
                                 bool random_quantiles = false, std::uint32_t instance_seed = 0) const;
    std::vector<double> restart(const std::vector<double>& current, int variable,
                                double lower, double upper) const;
    std::size_t accepted() const { return accepted_; }
    bool round_due() const { return accepted_ > 0 && accepted_ % capacity_ == 0; }

private:
    struct Entry {
        double loss;
        std::vector<double> values;
        std::vector<std::pair<std::size_t, double>> nonzero;
    };
    static Entry make_entry(double loss, const std::vector<double>& values);
    static double distance(const Entry& left, const Entry& right);
    std::size_t capacity_;
    std::size_t accepted_ = 0;
    std::vector<Entry> entries_;
    std::vector<std::vector<double>> distances_;
    std::vector<double> totals_;
};
