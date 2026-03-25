#pragma once
#include "Perm.h"
#include <functional>
#include <vector>

// Returns the group order (as BigInt = double, approximate for large groups).
BigInt schreierSims(const std::vector<Perm>& g,
                    std::function<void(const std::string&)> disp);
