#include "parallel.h"
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace std;
using Worker = solver::qp_solver;

ParallelSolver::ParallelSolver(char* filename, string output, double limit, int threads,
                              bool dynamic, size_t pool_size, bool resume)
    : dynamic_(dynamic), resume_(resume), paper_pool_(pool_size), k_(pool_size), result_path_(std::move(output)),
      time_limit_(limit), num_threads_(threads), filename_(filename),
      best_obj_value_(numeric_limits<double>::infinity()), started_(Clock::now()),
      deadline_(started_ + chrono::duration_cast<Clock::duration>(chrono::duration<double>(limit))) {
    events_.exceptions(ios::failbit | ios::badbit);
    events_.open(result_path_ + "/events.tsv");
    events_ << setprecision(15) << "event\tseconds\tvalue\tdetails\n";
    for (double t : {60., 300., 1000.}) if (t < limit) checkpoints_.push_back({t, {}});
    checkpoints_.push_back({limit, {}});
}

double ParallelSolver::elapsed() const {
    return chrono::duration<double>(Clock::now()-started_).count();
}

void ParallelSolver::set_minimize(bool minimize) {
    is_minimize_ = minimize;
    best_obj_value_ = minimize ? numeric_limits<double>::infinity() : -numeric_limits<double>::infinity();
}

char* ParallelSolver::get_filename() { return filename_; }
void ParallelSolver::get_best_obj() {
    if (isfinite(best_obj_value_)) cout << setprecision(17) << best_obj_value_ << endl;
    else cout << "NO_FEASIBLE_SOLUTION" << endl;
}

unique_ptr<Worker> ParallelSolver::make_worker(const Worker& m, int id, int mode) {
    auto w = make_unique<Worker>();
    w->is_minimize = m.is_minimize;
    w->_vars = m._vars;
    w->_constraints = m._constraints;
    w->_bool_vars = m._bool_vars;
    w->_int_vars = m._int_vars;
    w->_var_num = m._var_num;
    w->_bool_var_num = m._bool_var_num;
    w->_int_var_num = m._int_var_num;
    w->_cons_num = m._cons_num;
    w->_object_monoials = m._object_monoials;
    w->is_obj_quadratic = m.is_obj_quadratic;
    w->is_cons_quadratic = m.is_cons_quadratic;
    w->_obj_constant = m._obj_constant;
    w->_vars_in_obj = m._vars_in_obj;
    w->_vars_map = m._vars_map;
    w->avg_bound = m.avg_bound;
    w->portfolio_mode = mode;
    w->parallel_solver = this;
    w->parallel_tid = id;
    w->output_mode = 3;
    return w;
}

void ParallelSolver::update_best_solution(double loss, double constant, const vector<string>&,
                                          const vector<double>& values) {
    const double obj = (is_minimize_ ? loss : -loss) + constant;
    lock_guard<mutex> lock(trace_mutex_);
    if (!isfinite(obj) || (is_minimize_ ? obj >= best_obj_value_ : obj <= best_obj_value_)) return;
    const double t = elapsed();
    if (t > time_limit_) return;
    best_obj_value_ = obj;
    auto best = make_shared<Incumbent>(Incumbent{t, obj, values});
    for (auto& c : checkpoints_) if (t <= c.limit) c.best = best;
    events_ << "incumbent\t" << t << '\t' << obj << "\t\n" << flush;
}

void ParallelSolver::submit_paper(double loss, const vector<double>& values) {
    lock_guard<mutex> lock(paper_mutex_);
    if (pending_ || Clock::now() >= deadline_) return;
    if (paper_pool_.admit(loss, values) && paper_pool_.round_due() && num_threads_ > 1) {
        // Freeze this exact generation while the master replaces every worker's bounds.
        pending_ = true;
        pool_changed_.notify_one();
    }
}

vector<double> ParallelSolver::get_restart(const Worker& w) {
    if (!dynamic_) return get_diverse_solution(w._cur_assignment, w._best_object_value);
    const int v = w.partition_variable;
    const double inf = numeric_limits<double>::infinity();
    lock_guard<mutex> lock(paper_mutex_);
    if (pending_) return {};
    if (resume_) return paper_pool_.restart(w._cur_assignment, w.region);
    return paper_pool_.restart(w._cur_assignment, v,
        v >= 0 && w._vars[v].has_lower ? w._vars[v].lower : -inf,
        v >= 0 && w._vars[v].has_upper ? w._vars[v].upper : inf);
}

bool ParallelSolver::within_worker_bound(const Worker& w) {
    if (resume_) {
        if (w.region.accepts(w._cur_assignment, w._vars.size())) return true;
        ++invalid_bound_reports_;
        return false;
    }
    const int i = w.partition_variable;
    if (i < 0) return true;
    const auto& v = w._vars.at(i);
    const double x = w._cur_assignment.at(i);
    if ((!v.has_lower || x >= v.lower) && (!v.has_upper || x <= v.upper)) return true;
    ++invalid_bound_reports_;
    return false;
}

void ParallelSolver::retarget(const Worker& model, vector<unique_ptr<Worker>>& workers,
                              vector<thread>& threads, vector<WorkerRegion>& previous,
                              const vector<WorkerRegion>& targets, Handoff& record) {
    const int T = workers.size();
    const auto n = model._vars.size();
    record.targets = match_regions(previous, targets);
    vector<int> changed;
    for (int i=0; i<T; ++i) {
        if (previous[i] == targets[record.targets[i]]) {
            ++record.kept;
        } else {
            changed.push_back(i);
            workers[i]->stop_token->store(true);
        }
    }
    for (int i : changed) if (threads[i].joinable()) threads[i].join();
    // Unchanged workers are still searching. Read mutable worker state only after joining.
    shared_ptr<Incumbent> incumbent;
    {
        lock_guard<mutex> lock(trace_mutex_);
        incumbent = checkpoints_.back().best;
    }
    for (int i : changed) {
        auto& old = *workers[i];
        const auto& bound = targets[record.targets[i]];
        if (!bound.active) {
            auto parked=make_worker(model,i,old.portfolio_mode);
            parked->rds=old.rds;
            parked->stop_token->store(true);
            workers[i]=std::move(parked);
            previous[i]=bound;
            continue;
        }
        const bool current_ok = bound.accepts(old._cur_assignment,n);
        const bool best_ok = bound.accepts(old._best_assignment,n);
        vector<double> replacement;
        const vector<double>* seed = nullptr;
        if (current_ok) { seed = &old._cur_assignment; ++record.current; }
        else if (best_ok) { seed = &old._best_assignment; ++record.local_best; }
        else {
            // An interval can contain no pool solution. In that case initialize a fresh worker.
            const auto& reference = old._cur_assignment.size()==n ? old._cur_assignment :
                old._best_assignment.size()==n ? old._best_assignment :
                incumbent ? incumbent->values : old._cur_assignment;
            lock_guard<mutex> lock(paper_mutex_);
            replacement = paper_pool_.restart(reference, bound);
            if (bound.accepts(replacement,n)) { seed = &replacement; ++record.pool; }
            else ++record.fresh;
        }
        // Preserve the native integer search loop, including weights, tabu and RNG.
        // Preprocessed models depend on the old bounds and must be reconstructed.
        const bool in_place = seed && old.can_resume_balance(n);
        if (in_place) {
            if (current_ok && !old.handover_seed.empty() && !bound.accepts(old.handover_seed,n))
                ++record.superseded;
            old.prepare_partition_resume(current_ok ? nullptr : seed);
            const auto& next = old.handover_seed.empty() ? old._cur_assignment : old.handover_seed;
            if (!bound.accepts(next,n)) throw logic_error("incompatible pending assignment at handoff");
            if (!best_ok) {
                old._best_assignment.clear();
                old._best_object_value = numeric_limits<double>::infinity();
                old._non_improve_step = 0;
                old.is_feasible = false;
                old._object_weight = 0;
            }
            for (const auto& facet : previous[i].bounds) {
                const int prior = facet.variable;
                auto& v = old._vars[prior];
                const auto& base = model._vars[prior];
                v.has_lower = base.has_lower;
                v.has_upper = base.has_upper;
                if (v.has_lower) v.lower = base.lower;
                if (v.has_upper) v.upper = base.upper;
            }
            ++record.resumed;
        } else {
            auto fresh = make_worker(model,i,old.portfolio_mode);
            fresh->rds = old.rds;
            if (seed) { fresh->_cur_assignment = *seed; fresh->has_assignment = true; }
            workers[i] = std::move(fresh);
            ++record.rebuilt;
        }
        auto& w = *workers[i];
        w.region = bound;
        for (const auto& facet : bound.bounds) {
            auto& v = w._vars[facet.variable];
            if (facet.lower) {v.has_lower = true; v.lower = facet.value;}
            else {v.has_upper = true; v.upper = facet.value;}
        }
        previous[i] = bound;
    }
}

void ParallelSolver::log_partition(const Worker& model, const vector<Split>& split,
                                   size_t accepts, size_t workers, const Handoff* handoff) {
    lock_guard<mutex> lock(trace_mutex_);
    const double t = elapsed();
    ++round_;
    for (auto& c : checkpoints_) if (t <= c.limit) c.rounds = round_;
    events_ << "partition\t" << t << '\t' << round_ << "\taccepted=" << accepts
            << ",workers=" << workers;
    for (const auto& s : split) events_ << ',' << model._vars[s.variable].name << '=' << s.median;
    events_ << '\n' << flush;
    if (handoff) {
        const auto& h = *handoff;
        events_ << "intervals\t" << t << '\t' << round_ << '\t';
        for (std::size_t i = 0; i < h.intervals.size(); ++i)
            events_ << (i ? "," : "") << h.intervals[i].first << ':' << h.intervals[i].second;
        events_ << '\n';
        events_ << "handoff\t" << t << '\t' << round_ << "\tkept=" << h.kept << ",current=" << h.current
                << ",local_best=" << h.local_best << ",pool=" << h.pool << ",fresh=" << h.fresh
                << ",resumed=" << h.resumed << ",rebuilt=" << h.rebuilt << ",superseded=" << h.superseded << ",targets=";
        for (size_t i=0; i<h.targets.size(); ++i) events_ << (i ? ":" : "") << h.targets[i];
        events_ << '\n' << flush;
    }
}

void ParallelSolver::write_checkpoints(const Worker& model) {
    ofstream summary;
    summary.exceptions(ios::failbit | ios::badbit);
    summary.open(result_path_ + "/checkpoints.tsv.part");
    summary << setprecision(17) << "budget_s\tobjective\tfound_s\trounds\twitness\n";
    for (const auto& c : checkpoints_) {
        summary << c.limit << '\t';
        if (c.best) {
            const string stem = "solution_" + to_string(static_cast<long long>(c.limit * 1000000)) + ".tsv";
            ofstream out;
            out.exceptions(ios::failbit | ios::badbit);
            out.open(result_path_ + "/" + stem);
            if (c.best->values.size() != model._vars.size()) throw logic_error("incumbent has wrong size");
            out << setprecision(17);
            for (size_t i = 0; i < model._vars.size(); ++i)
                if (c.best->values[i] != 0) out << model._vars[i].name << '\t' << c.best->values[i] << '\n';
            out.close();
            summary << c.best->objective << '\t' << c.best->time << '\t' << c.rounds << '\t' << stem;
        } else {
            summary << "\t\t" << c.rounds << '\t';
        }
        summary << '\n';
    }
    summary.close();
    filesystem::rename(result_path_ + "/checkpoints.tsv.part", result_path_ + "/checkpoints.tsv");
}

void ParallelSolver::Solve() {
    Worker model{};
    model.parse_mps(filename_);
    set_minimize(model.is_minimize);
    const int T = num_threads_;
    const vector<int> modes{9,0,1,2,3,5,6,10,4,7,8};
    vector<unique_ptr<Worker>> workers(T);
    vector<thread> threads(T);
    vector<WorkerRegion> domains(T);
    vector<IntegerDomain> original(model._vars.size(), {0, -1});
    for (size_t i = 0; i < model._vars.size(); ++i) {
        const auto& v = model._vars[i];
        if ((v.is_int || v.is_bin) && v.has_lower && v.has_upper &&
            v.lower >= -0x1p53 && v.upper <= 0x1p53 && v.lower <= v.upper) {
            original[i] = {static_cast<long long>(ceil(v.lower)),
                           static_cast<long long>(floor(v.upper))};
        }
    }
    for (int i = 0; i < T; ++i)
        workers[i] = make_worker(model, i, i < static_cast<int>(modes.size()) ? modes[i] : 0);

    auto launch = [&](int begin) {
        for (int i = begin; i < T; ++i) {
            if (threads[i].joinable() || !domains[i].active) continue;
            Worker* w = workers[i].get();
            threads[i] = thread([this, w] {
                w->_cut_off = time_limit_ - elapsed();
                if (w->_cut_off > 0 && !w->stop_requested()) w->local_search();
            });
        }
    };
    auto stop = [&](int begin) {
        for (int i = begin; i < T; ++i) workers[i]->stop_token->store(true);
        for (int i = begin; i < T; ++i) if (threads[i].joinable()) threads[i].join();
    };
    const int first = dynamic_ ? 0 : T - (T/4)*3;
    events_ << "ready\t" << elapsed() << '\t' << T << "\tmode=" << (dynamic_ ? "dynamic" : "baseline")
            << (resume_ ? "_resume" : "") << ",pool=" << (dynamic_ ? k_ : MAX_SOLUTION_POOL_SIZE) << "\n" << flush;
    try {
        launch(0);
        const auto initial_search = Clock::now();
        while (Clock::now() < deadline_) {
            vector<Split> splits;
            vector<WorkerRegion> regions;
            Handoff record;
            size_t accepts = 0;
            if (dynamic_) {
                unique_lock<mutex> lock(paper_mutex_);
                if (!pool_changed_.wait_until(lock, deadline_, [&]{ return pending_; })) break;
                if (resume_) {
                    regions = paper_pool_.disjoint(T, original);
                    for (const auto& region : regions) {
                        if (!region.active) break;
                        const auto& bounds = region.bounds;
                        record.intervals.emplace_back(bounds[0].value, bounds[1].value);
                        splits.push_back({bounds[0].variable, bounds[1].value});
                    }
                } else splits = paper_pool_.partition(T/2);
                accepts = paper_pool_.accepted();
            } else {
                if (round_ || first == T) {
                    this_thread::sleep_until(deadline_);
                    break;
                }
                this_thread::sleep_until(min(deadline_, Clock::now() + chrono::seconds(1)));
                if (Clock::now() >= deadline_) break;
                if (Clock::now()-initial_search < chrono::seconds(10)) continue;
                {
                    boost::mutex::scoped_lock lock(pool_mutex_);
                    if (solution_pool_.size() < 2) continue;
                    accepts = baseline_accepts_;
                }
                for (auto [v,m] : get_most_diverse_variables()) splits.push_back({v,m});
            }
            if (Clock::now() >= deadline_) break;
            if (resume_) {
                retarget(model,workers,threads,domains,regions,record);
                if (Clock::now() >= deadline_) break;
                log_partition(model,splits,accepts,record.intervals.size(),&record);
                {
                    lock_guard<mutex> lock(paper_mutex_);
                    pending_ = false;
                }
                launch(0);
                continue;
            }
            stop(first);
            if (Clock::now() >= deadline_) break;
            // Always initialize from the unpartitioned master model. Old bounds
            // and worker-local search/propagation state expire together.
            for (int i = first; i < T; ++i) {
                const int local = i-first;
                const size_t pair = local/2;
                auto w = make_worker(model, dynamic_ ? i : static_cast<int>(pair), 0);
                w->is_need_update_solution = dynamic_;
                if (pair < splits.size()) {
                    const auto s = splits[pair];
                    w->partition_variable = s.variable;
                    auto& v = w->_vars[s.variable];
                    const bool integer = v.is_int || v.is_bin;
                    if (local % 2 == 0) {
                        const double bound = integer ? ceil(s.median) : s.median;
                        v.lower = v.has_lower ? max(v.lower, bound) : bound;
                        v.has_lower = true;
                    } else {
                        const double bound = integer ? floor(s.median) : s.median;
                        v.upper = v.has_upper ? min(v.upper, bound) : bound;
                        v.has_upper = true;
                    }
                }
                workers[i] = std::move(w);
            }
            if (Clock::now() >= deadline_) break;
            log_partition(model, splits, accepts, min<size_t>(T-first, 2*splits.size()));
            if (dynamic_) {
                lock_guard<mutex> lock(paper_mutex_);
                pending_ = false;
            }
            launch(first);
        }
        stop(0);
    } catch (...) {
        stop(0);
        throw;
    }
    events_ << "finished\t" << elapsed() << '\t' << round_ << "\taccepted="
            << (dynamic_ ? paper_pool_.accepted() : baseline_accepts_) << '\n' << flush;
    if (invalid_bound_reports_ != 0) throw logic_error("a worker reported an out-of-partition assignment");
    write_checkpoints(model);
    get_best_obj();
}

void ParallelSolver::add_to_solution_pool(
    double obj_value,
    double obj_constant,
    const std::vector<std::string> &var_name,
    const std::vector<double> &var_value)
{
    boost::mutex::scoped_lock lock(pool_mutex_);

    // 计算实际目标函数值
    double real_obj_value = is_minimize_ ? (obj_value + obj_constant) : (-obj_value + obj_constant);

    // 如果解集池为空，直接添加
    if (solution_pool_.empty())
    {
        solution_pool_.emplace_back(obj_value, obj_constant, var_name, var_value);
        ++baseline_accepts_;
        return;
    }

    // 如果解集池未满，检查质量门槛
    if (solution_pool_.size() < MAX_SOLUTION_POOL_SIZE)
    {
        // 找到当前最差解（仅用于质量门槛判断）
        auto worst_solution = std::min_element(solution_pool_.begin(), solution_pool_.end(),
                                               [this](const Solution &a, const Solution &b)
                                               {
                                                   double obj_a = is_minimize_ ? (a.obj_value + a.obj_constant) : (-a.obj_value + a.obj_constant);
                                                   double obj_b = is_minimize_ ? (b.obj_value + b.obj_constant) : (-b.obj_value + b.obj_constant);
                                                   return is_minimize_ ? (obj_a > obj_b) : (obj_a < obj_b);
                                               });

        double worst_obj = is_minimize_ ? (worst_solution->obj_value + worst_solution->obj_constant) : (-worst_solution->obj_value + worst_solution->obj_constant);

        double quality_threshold = worst_obj - (std::abs(worst_obj) * QUALITY_THRESHOLD);
        if (is_minimize_ && real_obj_value > quality_threshold)
        {
            return; // 新解质量不够好
        }
        if (!is_minimize_ && real_obj_value < quality_threshold)
        {
            return; // 新解质量不够好
        }

        // 解集池未满且通过质量门槛，直接添加
        solution_pool_.emplace_back(obj_value, obj_constant, var_name, var_value);
        ++baseline_accepts_;

        // 如果添加后恰好达到最大容量，初始化最差解
        if (solution_pool_.size() == MAX_SOLUTION_POOL_SIZE)
        {
            update_worst_solution();
        }
        return;
    }

    // 解集池已满，需要维护最差解
    if (solution_pool_.size() >= MAX_SOLUTION_POOL_SIZE)
    {
        // return;
        double worst_obj = is_minimize_ ? (solution_pool_[worst_solution_idx_].obj_value + solution_pool_[worst_solution_idx_].obj_constant) : (-solution_pool_[worst_solution_idx_].obj_value + solution_pool_[worst_solution_idx_].obj_constant);

        if (is_minimize_ && real_obj_value > worst_obj)
        {
            return;
        }
        if (!is_minimize_ && real_obj_value < worst_obj)
        {
            return;
        }

        // 直接用新解替换最差解
        solution_pool_[worst_solution_idx_] = Solution(obj_value, obj_constant, var_name, var_value);
        ++baseline_accepts_;
        // 重新计算最差解
        update_worst_solution();
    }
}

void ParallelSolver::update_worst_solution()
{
    if (solution_pool_.empty())
    {
        return;
    }

    // 只在解集池满时才更新最差解
    if (solution_pool_.size() < MAX_SOLUTION_POOL_SIZE)
    {
        return;
    }

    // 计算所有解的排名
    auto [obj_ranks, div_ranks] = calculate_ranks();

    // 找到评分最差的解
    worst_solution_rating_ = -std::numeric_limits<double>::max();
    for (size_t i = 0; i < solution_pool_.size(); ++i)
    {
        double rating = P_STAR * obj_ranks[i] + (1 - P_STAR) * div_ranks[i];
        if (rating > worst_solution_rating_)
        {
            worst_solution_rating_ = rating;
            worst_solution_idx_ = i;
        }
    }
}

double ParallelSolver::calculate_solution_diversity(const Solution &s1, const Solution &s2)
{
    if (s1.var_values.size() != s2.var_values.size())
    {
        return std::numeric_limits<double>::max();
    }

    double total_distance = 0.0;
    for (size_t i = 0; i < s1.var_values.size(); ++i)
    {
        total_distance += std::abs(s1.var_values[i] - s2.var_values[i]);
    }
    return total_distance / s1.var_values.size(); // 归一化距离
}

std::pair<std::vector<double>, std::vector<double>> ParallelSolver::calculate_ranks()
{
    std::vector<std::pair<double, size_t>> obj_values;
    std::vector<std::pair<double, size_t>> div_values;

    // 第一次遍历：计算目标值和多样性值
    for (size_t i = 0; i < solution_pool_.size(); ++i)
    {
        // 计算目标值
        double real_obj = is_minimize_ ? (solution_pool_[i].obj_value + solution_pool_[i].obj_constant) : (-solution_pool_[i].obj_value + solution_pool_[i].obj_constant);
        obj_values.emplace_back(real_obj, i);

        // 计算多样性值
        double div_value = 0.0;
        for (size_t j = 0; j < solution_pool_.size(); ++j)
        {
            if (i != j)
            {
                div_value += calculate_solution_diversity(solution_pool_[i], solution_pool_[j]);
            }
        }
        div_values.emplace_back(div_value, i);
    }

    // 根据目标值排序
    if (is_minimize_)
    {
        std::sort(obj_values.begin(), obj_values.end());
    }
    else
    {
        std::sort(obj_values.begin(), obj_values.end(), std::greater<>());
    }

    // 计算目标值排名
    std::vector<double> obj_ranks(solution_pool_.size());
    for (size_t i = 0; i < obj_values.size(); ++i)
    {
        obj_ranks[obj_values[i].second] = i + 1; // 排名从1开始
    }

    // 根据多样性值排序（从大到小）
    std::sort(div_values.begin(), div_values.end(), std::greater<>());

    std::vector<double> div_ranks(solution_pool_.size());
    for (size_t i = 0; i < div_values.size(); ++i)
    {
        div_ranks[div_values[i].second] = i + 1; // 排名从1开始
    }

    return {obj_ranks, div_ranks};
}

double ParallelSolver::calculate_variable_diversity(int var_idx)
{
    if (solution_pool_.size() < 2)
        return 0.0;

    double total_variance = 0.0;
    double mean = 0.0;

    // 计算均值
    for (const auto &solution : solution_pool_)
    {
        mean += solution.var_values[var_idx];
    }
    mean /= solution_pool_.size();

    // 计算方差
    for (const auto &solution : solution_pool_)
    {
        double diff = solution.var_values[var_idx] - mean;
        total_variance += diff * diff;
    }

    return total_variance / solution_pool_.size();
}

std::vector<std::pair<int, double>> ParallelSolver::get_most_diverse_variables()
{
    boost::mutex::scoped_lock lock(pool_mutex_);
    if (solution_pool_.empty())
        return std::vector<std::pair<int, double>>();

    const size_t num_vars = solution_pool_[0].var_values.size();
    const double EPSILON = 1e-6;            // 参与度阈值
    const double MIN_ACTIVATION_RATE = 0.1; // 最小参与度要求（10%）

    std::vector<std::pair<double, int>> var_scores;
    var_scores.reserve(num_vars);

    // 计算每个变量的方差和参与度
    for (size_t var_idx = 0; var_idx < num_vars; ++var_idx)
    {
        // 计算均值
        double mean = 0.0;
        int activation_count = 0;

        for (const auto &solution : solution_pool_)
        {
            mean += solution.var_values[var_idx];
            if (std::abs(solution.var_values[var_idx]) > EPSILON)
            {
                activation_count++;
            }
        }
        mean /= solution_pool_.size();

        // 计算方差
        double variance = 0.0;
        for (const auto &solution : solution_pool_)
        {
            double diff = solution.var_values[var_idx] - mean;
            variance += diff * diff;
        }
        variance /= solution_pool_.size();

        // 计算参与度
        double activation_rate = static_cast<double>(activation_count) / solution_pool_.size();

        // 如果参与度太低，跳过这个变量
        if (activation_rate == 0)
        {
            continue;
        }

        // 综合评分：方差 * 参与度
        double score = variance * activation_rate;
        var_scores.emplace_back(score, var_idx);
    }

    // 按综合评分降序排序
    std::sort(var_scores.begin(), var_scores.end(),
              [](const auto &a, const auto &b)
              { return a.first > b.first; });

    // 返回前 num_threads_ * 3/4 / 2 个变量的索引
    size_t num_selected_vars = (num_threads_ * 3) / 4 / 2;
    std::vector<int> result;
    for (size_t i = 0; i < std::min(num_selected_vars, var_scores.size()); ++i)
    {
        result.push_back(var_scores[i].second);
    }

    // 计算选中变量的中位数
    std::vector<std::pair<int, double>> result_with_median;
    for (int var_idx : result)
    {
        std::vector<double> values;
        for (const auto &solution : solution_pool_)
        {
            double value = solution.var_values[var_idx];
            if (std::abs(value) > EPSILON)
            {
                values.push_back(value);
            }
        }

        if (!values.empty())
        {
            std::sort(values.begin(), values.end());
            double median;
            size_t n = values.size();
            if (n % 2 == 0)
            {
                // median = (values[n / 2 - 1] + values[n / 2]) / 2.0;
                median = values[n / 2 - 1];
            }
            else
            {
                median = values[n / 2];
            }
            result_with_median.emplace_back(var_idx, median);
        }
    }

    return result_with_median;
}

std::vector<double> ParallelSolver::get_diverse_solution(
    const std::vector<double> &current_solution,
    double current_obj_value)
{
    boost::mutex::scoped_lock lock(pool_mutex_);

    if (solution_pool_.empty())
    {
        return {}; // 返回空解
    }

    // 计算当前解的目标函数值

    // 存储所有比当前解更好的解
    std::vector<std::pair<double, size_t>> better_solutions;

    for (size_t i = 0; i < solution_pool_.size(); ++i)
    {
        double similarity = calculate_solution_similarity(
            current_solution,
            solution_pool_[i].var_values);

        double obj_value = solution_pool_[i].obj_value + solution_pool_[i].obj_constant;

        // 如果是最小化问题
        if (is_minimize_)
        {
            if (obj_value < current_obj_value)
            {
                better_solutions.emplace_back(similarity, i);
            }
        }
        // 如果是最大化问题
        else
        {
            if (obj_value > current_obj_value)
            {
                better_solutions.emplace_back(similarity, i);
            }
        }
    }

    // 如果有更好的解，从中选择最不相似的
    if (!better_solutions.empty())
    {
        // 按相似度排序（从低到高）
        std::sort(better_solutions.begin(), better_solutions.end());

        // 选择最不相似的解
        size_t selected_idx = better_solutions[0].second;
        return {solution_pool_[selected_idx].var_values};
    }

    // 如果没有更好的解，从所有解中选择最不相似的
    return {}; // 返回空解
}

// 计算目标函数值的辅助函数
double ParallelSolver::calculate_solution_similarity(
    const std::vector<double> &sol1,
    const std::vector<double> &sol2)
{
    if (sol1.size() != sol2.size())
    {
        return std::numeric_limits<double>::max();
    }

    double similarity = 0.0;
    for (size_t i = 0; i < sol1.size(); ++i)
    {
        similarity += std::abs(sol1[i] - sol2[i]);
    }
    return similarity / sol1.size();
}

void ParallelSolver::divide_problem(const std::vector<int> &diverse_vars)
{
    // 这里实现问题划分的逻辑
    // 根据diverse_vars中的变量值范围进行划分
    // 具体实现取决于问题的具体特性
}

void ParallelSolver::solve_subproblems(const std::vector<int> &diverse_vars)
{
    // 这里实现子问题求解的逻辑
    // 使用部分线程来求解子问题
    // 具体实现取决于问题的具体特性
}

std::vector<ParallelSolver::VariableBound> ParallelSolver::analyze_variable_bounds()
{
    std::vector<VariableBound> bounds;
    if (solution_pool_.empty())
        return bounds;

    const size_t num_vars = solution_pool_[0].var_values.size();
    const double EPSILON = 1e-6; // 参与度阈值
    bounds.resize(num_vars);

    // 初始化所有变量的边界信息
    for (size_t var_idx = 0; var_idx < num_vars; ++var_idx)
    {
        bounds[var_idx].var_idx = var_idx;
        bounds[var_idx].min_value = std::numeric_limits<double>::max();
        bounds[var_idx].max_value = std::numeric_limits<double>::lowest();
        bounds[var_idx].mean_value = 0.0;
        bounds[var_idx].std_dev = 0.0;
        bounds[var_idx].activation_rate = 0.0;
    }

    // 第一次遍历：计算最小值、最大值和均值
    for (const auto &solution : solution_pool_)
    {
        for (size_t var_idx = 0; var_idx < num_vars; ++var_idx)
        {
            double value = solution.var_values[var_idx];
            bounds[var_idx].min_value = std::min(bounds[var_idx].min_value, value);
            bounds[var_idx].max_value = std::max(bounds[var_idx].max_value, value);
            bounds[var_idx].mean_value += value;

            if (std::abs(value) > EPSILON)
            {
                bounds[var_idx].activation_rate += 1.0;
            }
        }
    }

    // 计算均值和参与度
    for (auto &bound : bounds)
    {
        bound.mean_value /= solution_pool_.size();
        bound.activation_rate /= solution_pool_.size();
    }

    // 第二次遍历：计算标准差
    for (const auto &solution : solution_pool_)
    {
        for (size_t var_idx = 0; var_idx < num_vars; ++var_idx)
        {
            double diff = solution.var_values[var_idx] - bounds[var_idx].mean_value;
            bounds[var_idx].std_dev += diff * diff;
        }
    }

    // 完成标准差计算
    for (auto &bound : bounds)
    {
        bound.std_dev = std::sqrt(bound.std_dev / solution_pool_.size());
    }

    // 按综合评分排序（使用标准差和参与度的组合）
    std::sort(bounds.begin(), bounds.end(),
              [](const VariableBound &a, const VariableBound &b)
              {
                  double score_a = a.std_dev * a.activation_rate;
                  double score_b = b.std_dev * b.activation_rate;
                  return score_a > score_b;
              });

    return bounds;
}
