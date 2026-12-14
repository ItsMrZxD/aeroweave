// Uniform grid: the broad phase for collisions, neighbours and radio
// (docs/design.md section 4). It only narrows down who might be close; the
// caller does the exact test and sorts what it keeps, so results never depend
// on how the grid is cut.
#ifndef AW_GRID_H
#define AW_GRID_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace aw {

class Grid {
public:
    // Puts every point i with include[i] == include_value into a cell. Cells are
    // at least `min_cell` wide. Points outside width x height go in a border cell.
    // The x and y arrays must stay alive and unchanged only during this call.
    void build(double width, double height, double min_cell, const std::vector<double>& x,
               const std::vector<double>& y, const std::vector<int32_t>& include,
               int32_t include_value);

    // Calls f(i) for every point in a cell that overlaps the square around
    // (px, py) with half side `radius`. Each point at most once, in no particular
    // order; points further away than `radius` are among them.
    template <class F>
    void visit(double px, double py, double radius, F f) const {
        const double pad = radius * 1e-9 + 1e-9;  // rounding must not lose a point
        const int x0 = cell(px - radius - pad, per_x_, nx_);
        const int x1 = cell(px + radius + pad, per_x_, nx_);
        const int y0 = cell(py - radius - pad, per_y_, ny_);
        const int y1 = cell(py + radius + pad, per_y_, ny_);
        for (int cy = y0; cy <= y1; ++cy) {
            // Cells of one row lie next to each other in items_.
            const size_t row = static_cast<size_t>(cy) * static_cast<size_t>(nx_);
            const uint32_t end = start_[row + static_cast<size_t>(x1) + 1];
            for (uint32_t k = start_[row + static_cast<size_t>(x0)]; k < end; ++k) {
                f(static_cast<size_t>(items_[k]));
            }
        }
    }

private:
    // Never decreases as v grows, so a range of values maps to a range of cells.
    // Anything unusual (below the world, NaN) goes to cell 0.
    static int cell(double v, double per_unit, int count) {
        const double c = v * per_unit;
        if (!(c >= 1.0)) return 0;
        if (c >= count) return count - 1;
        return static_cast<int>(c);
    }

    int    nx_ = 1;
    int    ny_ = 1;
    double per_x_ = 0.0;  // cells per metre
    double per_y_ = 0.0;
    std::vector<uint32_t> start_{0, 0};  // cell c holds items_[start_[c] .. start_[c+1])
    std::vector<uint32_t> items_;
    std::vector<uint32_t> cell_of_;      // scratch
};

}  // namespace aw

#endif  // AW_GRID_H
