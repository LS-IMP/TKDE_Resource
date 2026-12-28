#include "../partition.h"
#include <cassert>
#include <limits>

int main() {
    PaperPool pool(4);
    assert(pool.admit(8, {0,2,1}));
    assert(!pool.admit(8, {0,2,1}));   // an identical resident does not advance the trigger
    assert(pool.admit(7, {0,3,1}));
    assert(pool.admit(6, {1,2,1}));
    assert(!pool.round_due());
    assert(pool.admit(5, {5,3,1}));
    assert(pool.round_due());
    auto split = pool.partition(2);
    assert(split.size()==2 && split[0].variable==0 && split[1].variable==1);
    assert(split[0].median==0.5 && split[1].median==2.5);
    // At an integral cutoff with median 0.5, the lower half is <=0, upper half >=1.
    const double inf=std::numeric_limits<double>::infinity();
    assert((pool.restart({0,2,1}, -1, -inf, inf)==std::vector<double>{5,3,1}));
    assert((pool.restart({0,2,1}, 0, -inf, 0)==std::vector<double>{0,3,1}));
    assert(pool.restart({0,2,1}, 0, -inf, 0)[0]==0);
    assert(pool.restart({0,2,1}, 0, 1, inf)[0]>=1);
    assert(pool.restart({0,2,1}, 0, 10, inf).empty());

    PaperPool turnover(2);
    assert(turnover.admit(3,{0,0}));
    assert(turnover.admit(2,{0,1}) && turnover.round_due());
    assert(turnover.admit(-10,{10,10}) && !turnover.round_due());
    assert(turnover.admit(-20,{100,100}) && turnover.round_due());
    assert(turnover.accepted()==4);

    auto whole = PartitionBound::from_median({0,0},true,true,0,10);
    auto fixed_zero = PartitionBound::from_median({0,0},false,true,0,10);
    auto left = PartitionBound::from_median({1,3.5},false,true,0,8);
    auto right = PartitionBound::from_median({1,3.5},true,true,0,8);
    assert(whole == PartitionBound{} && fixed_zero.variable == 0);
    assert(PartitionBound::from_median({1,8},false,true,0,8) == whole);
    assert(left.value==3 && right.value==4);
    assert(left.accepts({0,3},2) && !right.accepts({0,3},2));
    assert(!whole.accepts({},2));
    // Reordering the ranking and exchanging redundant halves must not restart workers.
    auto mapped=match_partitions({whole,left,right,whole},{right,whole,whole,left});
    assert((mapped==std::vector<int>{1,3,0,2}));
    auto moved=match_partitions({left,right},{right,PartitionBound{1,false,2}});
    assert((moved==std::vector<int>{1,0}));
}
