#include "partition.h"
#include <algorithm>
#include <stdexcept>

bool WorkerRegion::accepts(const std::vector<double>& values, std::size_t dimension) const {
    if (!active || values.size() != dimension) return false;
    for (const auto& b : bounds)
        if (!b.accepts(values, dimension)) return false;
    return true;
}

std::vector<int> match_regions(const std::vector<WorkerRegion>& previous, const std::vector<WorkerRegion>& targets) {
    if (previous.size() != targets.size()) throw std::logic_error("region count mismatch");
    std::vector<int> assignment(previous.size(), -1);
    std::vector<bool> used(targets.size());
    for (std::size_t i=0; i<previous.size(); ++i)
        for (std::size_t j=0; j<targets.size(); ++j)
            if (!used[j] && previous[i] == targets[j]) {
                assignment[i]=j; used[j]=true; break;
            }
    for (std::size_t i=0; i<previous.size(); ++i) {
        if (assignment[i]>=0) continue;
        int best=-1;
        for (std::size_t j=0; j<targets.size(); ++j) {
            if (used[j]) continue;
            int common=0;
            for (const auto& b : previous[i].bounds)
                if (std::find(targets[j].bounds.begin(),targets[j].bounds.end(),b)!=targets[j].bounds.end()) ++common;
            if (common>best) {best=common; assignment[i]=j;}
        }
        used[assignment[i]]=true;
    }
    return assignment;
}

std::vector<WorkerRegion> PaperPool::disjoint(
    std::size_t workers, const std::vector<IntegerDomain>& domains) const {
    const auto scores = relevance_scores();
    if (!workers || scores.empty() || domains.size() != scores.size())
        throw std::invalid_argument("invalid worker count, pool or domains");

    // Prefer variables that can supply a nonempty integer interval to every worker.
    std::size_t parts = 0;
    int selected = -1;
    for (std::size_t i = 0; i < scores.size(); ++i) {
        const auto [lo, hi] = domains[i];
        if (lo > hi) continue;
        const auto capacity = std::min(workers, static_cast<std::size_t>(hi - lo + 1));
        if (capacity > parts || (capacity == parts && scores[i] > scores[selected])) {
            parts = capacity;
            selected = static_cast<int>(i);
        }
    }
    if (selected < 0) throw std::invalid_argument("no bounded integer variable");

    const auto [lo, hi] = domains[selected];
    const long long size = hi - lo + 1;
    const long long width = size / static_cast<long long>(parts);
    const std::size_t extra = size % static_cast<long long>(parts);
    std::vector<WorkerRegion> regions(workers, WorkerRegion{false, {}});
    long long left = lo;
    for (std::size_t i = 0; i < parts; ++i) {
        const long long right = left + width - 1 + (i < extra);
        regions[i] = {true, {{selected, true, static_cast<double>(left)},
                             {selected, false, static_cast<double>(right)}}};
        left = right + 1;
    }
    return regions;
}

std::vector<double> PaperPool::restart(const std::vector<double>& current, const WorkerRegion& region) const {
    if (entries_.empty() || current.size() != entries_.front().values.size()) return {};
    const auto point=make_entry(0,current);
    const Entry* best=nullptr;
    double best_distance=-1;
    for (const auto& e : entries_) {
        if (!region.accepts(e.values,current.size())) continue;
        const double d=distance(point,e);
        if (d>best_distance) {best=&e;best_distance=d;}
    }
    return best ? best->values : std::vector<double>{};
}
