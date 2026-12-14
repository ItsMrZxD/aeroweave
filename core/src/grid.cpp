#include "grid.h"

#include <algorithm>
#include <cmath>

namespace aw {
namespace {

const uint32_t kNotIncluded = UINT32_MAX;
const int kMaxCellsPerAxis = 1024;

// How many cells fit along one side, from 1 to `most`.
int cells_along(double size, double min_cell, int most) {
    const double fit = size / min_cell;
    if (!(fit >= 1.0)) return 1;
    return fit >= most ? most : static_cast<int>(fit);
}

}  // namespace

void Grid::build(double width, double height, double min_cell, const std::vector<double>& x,
                 const std::vector<double>& y, const std::vector<int32_t>& include,
                 int32_t include_value) {
    const size_t n = x.size();
    // More cells than this would cost more to clear than they save.
    const int most = std::min(kMaxCellsPerAxis,
                              2 * static_cast<int>(std::sqrt(static_cast<double>(n))) + 1);
    nx_ = cells_along(width, min_cell, most);
    ny_ = cells_along(height, min_cell, most);
    per_x_ = nx_ / width;
    per_y_ = ny_ / height;

    // Counting sort: count per cell, running total, then place.
    const size_t cells = static_cast<size_t>(nx_) * static_cast<size_t>(ny_);
    start_.assign(cells + 1, 0);
    cell_of_.resize(n);
    for (size_t i = 0; i < n; ++i) {
        if (include[i] != include_value) {
            cell_of_[i] = kNotIncluded;
            continue;
        }
        const int c = cell(y[i], per_y_, ny_) * nx_ + cell(x[i], per_x_, nx_);
        cell_of_[i] = static_cast<uint32_t>(c);
        ++start_[static_cast<size_t>(c)];
    }
    uint32_t total = 0;
    for (size_t c = 0; c <= cells; ++c) {
        total += start_[c];
        start_[c] = total;  // end of cell c for now
    }
    items_.resize(total);
    for (size_t i = n; i-- > 0;) {
        if (cell_of_[i] == kNotIncluded) continue;
        items_[--start_[cell_of_[i]]] = static_cast<uint32_t>(i);  // ends at the start
    }
}

}  // namespace aw
