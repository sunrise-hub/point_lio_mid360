#pragma once
#include "common_types.hpp"
#include <string>



class PriorMapStage {
public:
    const CloudT::Ptr& getPriorMap() const;   

    void loadPriorMap(const std::string& path);

private:
    CloudT::Ptr prior_map_;
};