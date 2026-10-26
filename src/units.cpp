#include "units.h"

namespace vlm_planning {
constexpr double kmhToMps(double speedKmh){
    return speedKmh / 3.6;
}
}