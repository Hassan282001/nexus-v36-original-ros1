#include "grid_sampler.h"

#include "random_utility.hpp"

bool is_inside_grid(int x, int y, int num_grid_side_elements) {
    return x >= 0 && x < num_grid_side_elements && y >= 0 && y < num_grid_side_elements;
}

float interpolate(float value, float cell_value, float r) {
    return (1 - r) * value + r * cell_value;
}

GridBase::GridBase(float size, int resolution, const std::string file_path) :  m_file_path(file_path) {

    if (resolution % 2 == 0) {
        std::cout << "resolution must be an odd number, we will increment" << std::endl;
        resolution++;
    }

    grid_side = size;
    num_elements = resolution;
    num_elements_sq = num_elements * num_elements;
    num_elements_qu = num_elements_sq * num_elements;
    size_resolution_product = size * static_cast<float>(resolution);
    size_resolution_product_half = size_resolution_product / 2.0f;
}

std::pair<int, int> GridBase::_translate_coordinates(float x, float y) {
    int x_top_left = static_cast<int>((size_resolution_product_half + x) / grid_side);
    int y_top_left = static_cast<int>((size_resolution_product_half + y) / grid_side);

    if (x_top_left < 0 || x_top_left >= num_elements || y_top_left < 0 || y_top_left >= num_elements) {
        throw std::out_of_range("Point is outside of the grid bounds.");
    }

    x_top_left = std::min(x_top_left, num_elements - 1);
    y_top_left = std::min(y_top_left, num_elements - 1);

    return {x_top_left, y_top_left};
}

std::pair<float, float> GridBase::_inverse_translate_coordinates(int x_index, int y_index) {
    float x = x_index * grid_side - size_resolution_product_half + grid_side / 2.0f;
    float y = y_index * grid_side - size_resolution_product_half + grid_side / 2.0f;
    return {x, y};
}

Grid::Grid(float size, int resolution, std::string file_path) : GridBase(size, resolution, file_path) {
    grid.resize(num_elements, std::vector<float>(num_elements, 0));
}

void Grid::set_value(float x, float y, float value) {
    auto [x_index, y_index] = _translate_coordinates(x, y);
    if (is_inside_grid(x_index, y_index, num_elements)) {
        grid[x_index][y_index] = value;
    } else {
        throw std::out_of_range("Point is outside of the grid bounds.");
    }
}

float Grid::get_value(float x, float y) {
    auto [x_index, y_index] = _translate_coordinates(x, y);
    if (is_inside_grid(x_index, y_index, num_elements)) {
        return grid[x_index][y_index];
    } else {
        throw std::out_of_range("Point is outside of the grid bounds.");
    }
}

float Grid::bilinear_interpolation(float x_outer, float y_outer, float x_inner, float y_inner) {
    // Translate coordinates from center-origin to top-left-origin
    float x = size_resolution_product_half + x_inner;
    float y = size_resolution_product_half + y_inner;
        
    // Indices of the containing grid cell
    int x1 = static_cast<int>(x / grid_side);
    int y1 = static_cast<int>(y / grid_side);

    // Vector of center of containing grid cell
    float v_x = grid_side * (x1 + 0.5f);
    float v_y = grid_side * (y1 + 0.5f);

    float dx = x - v_x;
    float dy = y - v_y;

    bool bot = dx > 0 && is_inside_grid(x1 + 1, y1, num_elements);
    bool top = dx < 0 && is_inside_grid(x1 - 1, y1, num_elements);
    bool right = dy > 0 && is_inside_grid(x1, y1 + 1, num_elements);
    bool left = dy < 0 && is_inside_grid(x1, y1 - 1, num_elements);

    int num_interp = 0;
    float v_accum = 0.0f;
    float rx = std::abs(dx) / grid_side;
    float ry = std::abs(dy) / grid_side;

    float value = grid[x1][y1];

    // Calculate interpolation for each direction if applicable
    if (left) {
        float value_left;
        value_left = grid[x1][y1 - 1];

        if (value_left != 0)
        {
            v_accum += interpolate(value, value_left, ry);
            num_interp++;
        }
        
    }

    if (top) {
        float value_top;
        value_top = grid[x1 - 1][y1];
        
        if (value_top != 0)
        {    
            v_accum += interpolate(value, value_top, rx);
            num_interp++;
        }

    }

    if (right) {

        float value_right;
        value_right = grid[x1][y1 + 1];
        
        if (value_right != 0)
        {
            v_accum += interpolate(value, value_right, ry);
            num_interp++;
        }
    }

    if (bot) {

        float value_bot;
        value_bot = grid[x1 + 1][y1];
        
        if (value_bot != 0)
        {
            v_accum += interpolate(value, value_bot, rx);
            num_interp++;
        }
        
    }

    v_accum = (num_interp > 0) ? (v_accum / num_interp) : value;
    return v_accum;
}

OuterGrid::OuterGrid(float size, int resolution, const std::string file_path) 
    : GridBase(size, resolution, file_path), grid(num_elements, std::vector<Grid>(num_elements, Grid(size, resolution, file_path))) 
    {
    }

void OuterGrid::write_grid_to_file(const std::string& filename) {
    try {
        // Check if the file exists and delete it
        if (fs::exists(filename)) {
            fs::remove(filename);
            std::cout << "Removing existing file: " << filename << std::endl;
        }

        std::ofstream file(filename, std::ios::binary);
        if (!file) {
            throw std::runtime_error("Error opening file for writing.");
        }

        for (const auto& outer_grid : grid) {
            for (const auto& inner_grid : outer_grid) {
                for (const auto& row : inner_grid.grid) {
                    for (const auto value : row) {
                        file.write(reinterpret_cast<const char*>(&value), sizeof(value));
                    }
                }
            }
        }

        std::cout << "Grid values written to '" << filename << "' successfully." << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "Error writing grid values to '" << filename << "': " << e.what() << std::endl;
    }
}

void OuterGrid::set_value(float x, float y, float x_inner, float y_inner, float value) {
    auto [x_index, y_index] = _translate_coordinates(x, y);

    if (is_inside_grid(x_index, y_index, num_elements)) {
        grid[x_index][y_index].set_value(x_inner, y_inner, value);
    } else {
        throw std::out_of_range("Point is outside of the grid bounds.");
    }
}

float OuterGrid::get_value(float x, float y, float x_inner, float y_inner) {
    auto [x_index, y_index] = _translate_coordinates(x, y);

    if (is_inside_grid(x_index, y_index, num_elements)) {
        return grid[x_index][y_index].get_value(x_inner, y_inner);
    } else {
        throw std::out_of_range("Point is outside of the grid bounds.");
    }
}

float OuterGrid::bilinear_interpolation(float x_outer, float y_outer, float x_inner, float y_inner) {
    // Translate coordinates from center-origin to top-left-origin
    float x = size_resolution_product_half + x_outer;
    float y = size_resolution_product_half + y_outer;
    
    // Indices of the containing grid cell
    int x1 = static_cast<int>(x / grid_side);
    int y1 = static_cast<int>(y / grid_side);

    // Vector of center of containing grid cell
    float v_x = grid_side * (x1 + 0.5f);
    float v_y = grid_side * (y1 + 0.5f);

    float dx = x - v_x;
    float dy = y - v_y;

    bool bot = dx > 0 && is_inside_grid(x1 + 1, y1, num_elements);
    bool top = dx < 0 && is_inside_grid(x1 - 1, y1, num_elements);
    bool right = dy > 0 && is_inside_grid(x1, y1 + 1, num_elements);
    bool left = dy < 0 && is_inside_grid(x1, y1 - 1, num_elements);
    
    int num_interp = 0;
    float v_accum = 0.0f;
    float rx = std::abs(dx) / grid_side;
    float ry = std::abs(dy) / grid_side;
    
    float value = grid[x1][y1].bilinear_interpolation(x_outer, y_outer, x_inner, y_inner);

    if (value == 0) {
        throw std::invalid_argument("Value is Zero for " + std::to_string(x_outer) + " " + std::to_string(y_outer) + " " + std::to_string(x_inner) + " " + std::to_string(y_inner));
    }

    // Calculate interpolation for each direction if applicable
    if (left) {
        float value_left = grid[x1][y1 - 1].bilinear_interpolation(x_outer, y_outer, x_inner, y_inner);
        if (value_left != 0) {
            v_accum += interpolate(value, value_left, ry);
            num_interp++;
        }
    }

    if (top) {
        float value_top = grid[x1 - 1][y1].bilinear_interpolation(x_outer, y_outer, x_inner, y_inner);
        if (value_top != 0) {
            v_accum += interpolate(value, value_top, rx);
            num_interp++;
        }
    }

    if (right) {
        float value_right = grid[x1][y1 + 1].bilinear_interpolation(x_outer, y_outer, x_inner, y_inner);
        if (value_right != 0) {
            v_accum += interpolate(value, value_right, ry);
            num_interp++;
        }
    }

    if (bot) {
        float value_bot = grid[x1 + 1][y1].bilinear_interpolation(x_outer, y_outer, x_inner, y_inner);
        if (value_bot != 0) {
            v_accum += interpolate(value, value_bot, rx);
            num_interp++;
        }
    }

    v_accum = (num_interp > 0) ? (v_accum / num_interp) : value;
    return v_accum;
}

void OuterGrid::read_values_from_file() {

    std::ifstream in_file(m_file_path, std::ios::binary);
    if (!in_file.is_open()) {
        throw std::runtime_error("Unable to open file for reading");
    }

    this->grid.clear();
    for (int i = 0; i < num_elements; ++i) {
        std::vector<Grid> row;
        for (int j = 0; j < num_elements; ++j) {
            // Create a Grid object with appropriate constructor arguments
            Grid gridObj(grid_side, num_elements, m_file_path);

            // Resize the internal grid of the Grid object
            gridObj.grid.resize(num_elements);
            for (int x = 0; x < num_elements; ++x) {
                gridObj.grid[x].resize(num_elements);
                for (int y = 0; y < num_elements; ++y) {
                    float value;
                    in_file.read(reinterpret_cast<char*>(&value), sizeof(value));
                    gridObj.grid[x][y] = value;
                }
            }

            // Add the Grid object to the row
            row.push_back(std::move(gridObj));
        }
        // Add the row to the grid
        this->grid.push_back(std::move(row));
    }

    in_file.close();
}