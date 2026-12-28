#pragma once

#include "sol.h"
#include "partition.h"
#include <condition_variable>
#include "propagation.h"
#include <vector>
#include <thread>
#include <boost/thread.hpp>
#include <boost/thread/thread.hpp>
#include <mutex>
#include <sys/stat.h>
#include <sys/types.h>
#include <atomic>
// #include <fmt/format.h>
#include <queue>
#include <unordered_set>
#include <algorithm>
#include <cmath>
#include <numeric>

// 函数声明
void *WorkerSolve(void *arg);

// 解集池中的解结构
struct Solution
{
    double obj_value;
    double obj_constant;
    std::vector<std::string> var_names;
    std::vector<double> var_values;
    double timestamp;

    Solution(double obj, double constant,
             const std::vector<std::string> &names,
             const std::vector<double> &values)
        : obj_value(obj), obj_constant(constant),
          var_names(names), var_values(values),
          timestamp(std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::high_resolution_clock::now().time_since_epoch())
                        .count() /
                    1000000.0) {}
};

class ParallelSolver
{
public:
    ParallelSolver(char *filename, std::string result_path, double time_limit, int num_threads,
                   bool dynamic = false, std::size_t pool_size = 100, bool resume = false);
    void Solve();
    void update_best_solution(
        double obj_value,
        double obj_constant,
        const std::vector<std::string> &var_name,
        const std::vector<double> &var_value);
    void set_minimize(bool is_minimize);
    char *get_filename();
    void get_best_obj();
    void add_to_solution_pool(double obj_value,
                              double obj_constant,
                              const std::vector<std::string> &var_name,
                              const std::vector<double> &var_value);

// private:
    // 解集池相关常量
    static const size_t MAX_SOLUTION_POOL_SIZE = 10;  // 解集池最大容量
    static constexpr double QUALITY_THRESHOLD = 0.05; // 质量门槛（5%）
    static constexpr double P_STAR = 0.7;             // 目标值权重

    // 解集池相关
    std::vector<Solution> solution_pool_; // 解集池
    mutable boost::mutex pool_mutex_;     // 解集池互斥锁
    size_t worst_solution_idx_;           // 当前最差解的索引
    double worst_solution_rating_;        // 当前最差解的评分

    // 解集池管理方法
    double calculate_solution_diversity(const Solution &s1, const Solution &s2);
    double calculate_mixed_rating(const Solution &solution,
                                  const std::vector<double> &obj_ranks,
                                  const std::vector<double> &div_ranks);
    std::pair<std::vector<double>, std::vector<double>> calculate_ranks();
    void update_worst_solution(); // 更新最差解

    // 新增函数声明
    std::vector<std::pair<int, double>> get_most_diverse_variables(); // 获取差异性最大的变量及中位数
    void divide_problem(const std::vector<int> &diverse_vars);        // 划分问题
    double calculate_variable_diversity(int var_idx);                 // 计算单个变量的多样性
    void solve_subproblems(const std::vector<int> &diverse_vars);     // 解决子问题

    std::vector<double> get_diverse_solution(
        const std::vector<double> &current_solution,
        double current_obj_value);
    double calculate_solution_similarity(
        const std::vector<double> &sol1,
        const std::vector<double> &sol2);
    // 新增方法：分析变量边界
    struct VariableBound
    {
        int var_idx;
        double min_value;
        double max_value;
        double mean_value;
        double std_dev;
        double activation_rate;
    };
    std::vector<VariableBound> analyze_variable_bounds(); // 分析所有变量的边界

    bool dynamic_mode() const { return dynamic_; }
    bool resume_mode() const { return resume_; }
    double search_progress() const { return std::min(1.0, elapsed() / time_limit_); }
    bool within_worker_bound(const solver::qp_solver& w);
    void submit_paper(double loss, const std::vector<double>& values);
    std::vector<double> get_restart(const solver::qp_solver& worker);
    void record_restart(int worker, int stagnant_steps);

private:
    using Clock = std::chrono::steady_clock;
    struct Incumbent {
        double time, objective;
        std::vector<double> values;
    };
    struct Checkpoint {
        double limit;
        std::shared_ptr<Incumbent> best;
        std::size_t rounds = 0;
    };
    std::unique_ptr<solver::qp_solver> make_worker(const solver::qp_solver& model, int id, int mode);
    struct Handoff {
        std::vector<int> targets;
        int kept=0, current=0, local_best=0, pool=0, fresh=0, resumed=0, rebuilt=0, superseded=0;
    };
    void retarget(const solver::qp_solver& model, std::vector<std::unique_ptr<solver::qp_solver>>& workers,
                  std::vector<std::thread>& threads, std::vector<PartitionBound>& previous,
                  const std::vector<Split>& splits, Handoff& record);
    void log_partition(const solver::qp_solver& model, const std::vector<Split>& split,
                       std::size_t accepts, std::size_t workers, const Handoff* handoff = nullptr);
    void write_checkpoints(const solver::qp_solver& model);
    double elapsed() const;

    bool dynamic_;
    bool resume_;
    std::atomic<std::size_t> invalid_bound_reports_{0};
    PaperPool paper_pool_;
    std::size_t k_, round_ = 0, baseline_accepts_ = 0;
    bool pending_ = false;
    std::condition_variable pool_changed_;
    std::mutex paper_mutex_, trace_mutex_;
    std::ofstream events_;
    std::vector<Checkpoint> checkpoints_;
    std::string result_path_;
    double time_limit_;
    bool is_minimize_ = true;
    int num_threads_;
    char* filename_;
    double best_obj_value_;
    Clock::time_point started_, deadline_;
};
