#include "../parallel.h"
#include <cassert>

int main() {
    solver::qp_solver worker{};
    worker._cur_assignment = {0,2};
    std::vector<Float> queued{5,2}, replacement{3,2};
    const PartitionBound first{0,true,5}, next{0,false,0};
    assert(first.accepts(queued,2) && !next.accepts(queued,2));

    // The master assigns a seed, then issues another cut before this worker runs.
    worker.prepare_partition_resume(&queued);
    assert(worker.resume_balance && worker.handover_seed==queued);
    worker.stop_token->store(true);
    worker.prepare_partition_resume(nullptr);
    assert(!worker.stop_requested() && worker.handover_seed.empty());
    assert(next.accepts(worker._cur_assignment,2));

    // A different replacement must overwrite an unconsumed seed as well.
    worker.prepare_partition_resume(&queued);
    worker.prepare_partition_resume(&replacement);
    assert(worker.handover_seed==replacement);
}
