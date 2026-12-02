#ifndef GRID_SAMPLER_H_
#define GRID_SAMPLER_H_

#include <iostream>
#include <vector>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <filesystem>
#include <stdexcept>
#include <assert.h>

namespace fs = std::filesystem;

bool is_inside_grid(int x, int y, int num_grid_side_elements) ;
float interpolate(float value, float cell_value, float r);

class GridBase {
public:
    float grid_side;
    int num_elements;
    int num_elements_sq;
    int num_elements_qu;
    float size_resolution_product;
    float size_resolution_product_half;
    std::string m_file_path;

    GridBase(float size, int resolution, const std::string file_path);
    std::pair<int, int> _translate_coordinates(float x, float y);
    std::pair<float, float> _inverse_translate_coordinates(int x_index, int y_index);

};

class Grid : public GridBase {
public:
    std::vector<std::vector<float>> grid;
    Grid(float size, int resolution, std::string file_path);
    void set_value(float x, float y, float value);
    float get_value(float x, float y);
    float bilinear_interpolation(float x_outer, float y_outer, float x_inner, float y_inner);
    
};

class OuterGrid : public GridBase {
private:
    std::vector<std::vector<Grid>> grid;

public:
    OuterGrid(float size, int resolution, const std::string file_path);
    void write_grid_to_file(const std::string& filename);
    void set_value(float x, float y, float x_inner, float y_inner, float value);
    float get_value(float x, float y, float x_inner, float y_inner);
    float bilinear_interpolation(float x_outer, float y_outer, float x_inner, float y_inner);
    void read_values_from_file();
};

#endif