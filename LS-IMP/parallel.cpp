#include "parallel.h"
#include <sys/stat.h>
#include <sys/types.h>
#include <iomanip>
#include <iostream>
// #include <fmt/format.h>
using namespace std;

ParallelSolver::ParallelSolver(
    char *filename,
    std::string result_path,
    double time_limit,
    int num_threads)
    : time_limit_(time_limit),
      num_threads_(num_threads),
      filename_(filename),
      result_path_(result_path),
      best_obj_value_(std::numeric_limits<double>::max()),
      ls_start_time(std::chrono::high_resolution_clock::now()),
      best_obj_value_idx_(0),
      output_flag_(false)
{
    // mkdir(result_path_.c_str(), 0777);
    // std::string result_file_path = result_path_ + "/ResultFile";
    // result_file_.open(result_file_path, std::ios::out);

    // struct stat file_stat;
    // if (stat(filename, &file_stat) == 0)
    // {
    //     if (file_stat.st_size > 314572800)
    //     {
    //         num_threads_ = std::min(num_threads_, 4);
    //     }
    //     else if (file_stat.st_size > 209715200)
    //     {
    //         num_threads_ = std::min(num_threads_, 6);
    //     }
    // }
    // num_threads_ = std::min(num_threads_, 8);
}

void *WorkerSolve(void *arg)
{
    solver::qp_solver *solver = (solver::qp_solver *)arg;
    // cout << "solver[" << solver->parallel_tid << "] starting local search" << endl;
    solver->local_search();
    // if (solver->parallel_tid ==2) solver->print_formula();
    if (solver->bug_flag)
        cout << "error " << endl;
    // if (solver->restart_flag)
    // {
    //   cout << solver->portfolio_mode << "restart " << endl;
    // }
    return nullptr;
}

void ParallelSolver::set_minimize(bool is_minimize)
{
    is_minimize_ = is_minimize;
    if (is_minimize_)
        best_obj_value_ = std::numeric_limits<double>::max();
    else
        best_obj_value_ = std::numeric_limits<double>::min();
    output_flag_ = true;
}

char *ParallelSolver::get_filename()
{
    return filename_;
}

void ParallelSolver::Solve()
{
    int par_num = (num_threads_ / 4) * 3;
    int main_num = num_threads_ - par_num;
    int restart_num = par_num;
    std::vector<solver::qp_solver *> solver_(num_threads_);
    std::vector<solver::qp_solver *> restart_solver_(par_num);
    // std::vector<pthread_t> workerPtr(num_threads_);
    // std::vector<std::thread> workerPtr(num_threads_);
    std::vector<pthread_t> main_workerPtr(main_num);
    std::vector<pthread_t> par_workerPtr(par_num);
    std::vector<pthread_t> restart_workerPtr(par_num);

    solver::qp_solver *master_solver = new solver::qp_solver;
    master_solver->parse_mps(filename_);
    bool is_minimize = master_solver->is_minimize;
    set_minimize(is_minimize);

    std::vector<int> port_mode(num_threads_);
    std::vector<int> sub_mode = {9, 0, 1, 2, 3, 5, 6, 10, 4, 7, 8};
    for (int i = 0; i < num_threads_; i++)
    {
        if (i <= 10)
            port_mode[i] = sub_mode[i];
        else
            port_mode[i] = 0;
    }

    // 初始化求解器
    for (int i = 0; i < num_threads_; i++)
    {
        solver_[i] = new solver::qp_solver;
        solver_[i]->is_minimize = is_minimize;
        solver_[i]->_vars = master_solver->_vars;
        solver_[i]->_constraints = master_solver->_constraints;
        solver_[i]->_bool_vars = master_solver->_bool_vars;
        solver_[i]->_int_vars = master_solver->_int_vars;
        solver_[i]->_var_num = master_solver->_var_num;
        solver_[i]->_bool_var_num = master_solver->_bool_var_num;
        solver_[i]->_int_var_num = master_solver->_int_var_num;
        solver_[i]->_cons_num = master_solver->_cons_num;
        solver_[i]->_object_monoials = master_solver->_object_monoials;
        solver_[i]->is_obj_quadratic = master_solver->is_obj_quadratic;
        solver_[i]->is_cons_quadratic = master_solver->is_cons_quadratic;
        solver_[i]->_obj_constant = master_solver->_obj_constant;
        solver_[i]->_vars_in_obj = master_solver->_vars_in_obj;
        solver_[i]->_vars_map = master_solver->_vars_map;
        solver_[i]->avg_bound = master_solver->avg_bound;

        solver_[i]->portfolio_mode = port_mode[i];
        solver_[i]->parallel_solver = this;
        solver_[i]->parallel_tid = i;
        solver_[i]->output_mode = 3;
        solver_[i]->_cut_off = time_limit_;
    }

    for (int i = 0; i < main_num; i++)
    {
        pthread_create(&main_workerPtr[i], NULL, WorkerSolve, (void *)solver_[i]);
    }
    // auto start = std::chrono::high_resolution_clock::now();
    for (int i = 0; i < par_num; i++)
    {
        pthread_create(&par_workerPtr[i], NULL, WorkerSolve, (void *)solver_[i + main_num]);
    }
    // auto end = std::chrono::high_resolution_clock::now();
    // auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
    //                            end - start)
    //                            .count();
    // std::cout << "Time taken to create and start worker threads: " << elapsed<< " seconds" << std::endl;
    // 创建并启动工作线程
    // for (int i = 0; i < num_threads_; i++)
    //     pthread_create(&workerPtr[i], NULL, WorkerSolve, (void *)solver_[i]);

    // 监控解集池和时间
    auto start_time = std::chrono::high_resolution_clock::now();
    bool problem_divided = false;
    // problem_divided = true;
    while (!problem_divided)
    {
        std::this_thread::sleep_for(std::chrono::seconds(1));

        auto current_time = std::chrono::high_resolution_clock::now();
        auto elapsed_seconds = std::chrono::duration_cast<std::chrono::seconds>(
                                   current_time - start_time)
                                   .count();
        {
            // boost::mutex::scoped_lock lock(pool_mutex_);
            if ((elapsed_seconds >= 10 && solution_pool_.size() >= 2))
            {
                std::vector<std::pair<int, double>> diverse_vars = get_most_diverse_variables();
                for (int i = 0; i < par_num; i++)
                {
                    solver_[i + main_num]->stop_flag = true; // 需要在qp_solver类加bool stop_flag
                }
                // 等待这些线程结束
                for (int i = 0; i < par_num; i++)
                {
                    pthread_join(par_workerPtr[i], NULL);
                }
                double cut_off_restart = time_limit_ - elapsed_seconds;
                // cout << "cut_off_restart: " << cut_off_restart << endl;
                // 2. 划分问题,构造约束，传进去
                // divide_problem(diverse_vars);  // 这里传入变量索引和中位数
                if (diverse_vars.size() * 2 > restart_num)
                {
                    // 处理错误情况
                    std::cout << "Too many diverse variables for restart solvers" << std::endl;
                    return;
                }
                for (int i = 0; i < diverse_vars.size(); i++)
                {
                    // cout << "diverse_vars[" << i << "]: " << master_solver->_vars[diverse_vars[i].first].name << " " << diverse_vars[i].second << endl;
                    for (int j = 0; j < 2; j++)
                    {
                        int index = i * 2 + j;
                        restart_solver_[index] = new solver::qp_solver;
                        restart_solver_[index]->is_need_update_solution = false;
                        restart_solver_[index]->is_minimize = is_minimize;
                        restart_solver_[index]->_vars = master_solver->_vars;
                        restart_solver_[index]->_constraints = master_solver->_constraints;
                        restart_solver_[index]->_bool_vars = master_solver->_bool_vars;
                        restart_solver_[index]->_int_vars = master_solver->_int_vars;
                        restart_solver_[index]->_var_num = master_solver->_var_num;
                        restart_solver_[index]->_bool_var_num = master_solver->_bool_var_num;
                        restart_solver_[index]->_int_var_num = master_solver->_int_var_num;
                        restart_solver_[index]->_cons_num = master_solver->_cons_num;
                        restart_solver_[index]->_object_monoials = master_solver->_object_monoials;
                        restart_solver_[index]->is_obj_quadratic = master_solver->is_obj_quadratic;
                        restart_solver_[index]->is_cons_quadratic = master_solver->is_cons_quadratic;
                        restart_solver_[index]->_obj_constant = master_solver->_obj_constant;
                        restart_solver_[index]->_vars_in_obj = master_solver->_vars_in_obj;
                        restart_solver_[index]->_vars_map = master_solver->_vars_map;
                        restart_solver_[index]->avg_bound = master_solver->avg_bound;
                        restart_solver_[index]->portfolio_mode = 0;
                        restart_solver_[index]->parallel_solver = this;
                        restart_solver_[index]->parallel_tid = i;
                        restart_solver_[index]->output_mode = 3;
                        restart_solver_[index]->_cut_off = cut_off_restart;
                        if (j == 0)
                        {
                            restart_solver_[index]->_vars[diverse_vars[i].first].lower = diverse_vars[i].second;
                            restart_solver_[index]->_vars[diverse_vars[i].first].has_lower = true;
                        }
                        else
                        {
                            restart_solver_[index]->_vars[diverse_vars[i].first].upper = diverse_vars[i].second;
                            restart_solver_[index]->_vars[diverse_vars[i].first].has_upper = true;
                        }
                    }
                }
                // 3. 重新启动线程
                for (int i = 0; i < par_num; i++)
                {
                    // 设置重启
                    pthread_create(&restart_workerPtr[i], NULL, WorkerSolve, (void *)restart_solver_[i]);
                }
                // 划分问题
                // divide_problem(diverse_vars);//划分约束

                // 解决子问题
                // solve_subproblems(diverse_vars);//把约束重新加入进去

                problem_divided = true;
            }
        }
    }

    // 等待所有线程完成,放解集池很花费时间！！！
    for (int i = 0; i < main_num; i++)
        pthread_join(main_workerPtr[i], NULL);
    for (int i = 0; i < restart_num; i++)
        pthread_join(restart_workerPtr[i], NULL);
    cout << best_obj_value_ << endl;
    delete master_solver;
    for (int i = 0; i < num_threads_; i++)
    {
        delete solver_[i];
    }
    for (int i = 0; i < restart_num; i++)
    {
        delete restart_solver_[i];
    }
}

void ParallelSolver::update_best_solution(
    double temp_obj_value,
    double temp_obj_constant,
    const std::vector<std::string> &var_name,
    const std::vector<double> &var_value)
{
    boost::mutex::scoped_lock lock(mutexTree_);
    if (!output_flag_)
        return;
    if (is_minimize_)
    {
        double real_obj_value = temp_obj_value + temp_obj_constant;
        if (real_obj_value >= best_obj_value_)
            return;
        best_obj_value_ = real_obj_value;
    }
    else
    {
        double real_obj_value = -temp_obj_value + temp_obj_constant;
        if (real_obj_value <= best_obj_value_)
            return;
        best_obj_value_ = real_obj_value;
    }
    best_obj_value_idx_ += 1;
    // 输出解、时间、解文件到指定的路径文件
    // std::string solution_file_path = result_path_ + "/SolutionFile" + std::to_string(best_obj_value_idx_);
    // std::ofstream solution_file(solution_file_path);
    // solution_file << "Variable_name" << "       " << "Variable_value" << std::endl;
    // for (int i = 0; i < var_name.size(); i++)
    //   solution_file << var_name[i] << "       " << fmt::format("{}", var_value[i]) << std::endl;

    // result_file_ << fmt::format("{:.3f}", ElapsedTime()) << "                        " << fmt::format("{}", best_obj_value_) << std::endl;
    // solution_file.close();
    // if (is_minimize_)
    //   cout << fmt::format("{}", ElapsedTime()) << "       " << fmt::format("{}", best_obj_value_) << endl;
    // else
    //   cout << fmt::format("{}", ElapsedTime()) << "       " << fmt::format("{}", -best_obj_value_) << endl;
}

// ... 保持现有代码不变 ...

void ParallelSolver::get_best_obj()
{
    if (best_obj_value_ != std::numeric_limits<double>::max() &&
        best_obj_value_ != std::numeric_limits<double>::min())
        // std::cout << fmt::format("{}", best_obj_value_) << endl;
        std::cout << best_obj_value_ << endl;
    else
        std::cout << INT64_MAX;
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