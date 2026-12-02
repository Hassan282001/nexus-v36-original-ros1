#include <vector>

class Particle
{
public:
    std::vector<double> position;
    double cost;
    std::vector<double> velocity;
    double best_cost;
    std::vector<double> best_position;

    Particle(int size)
    {
        for (int i = 0; i < size; i++)
        {
            position.push_back(0);
            velocity.push_back(0);
            best_position.push_back(0);
        }
        cost = 0;
        best_cost = 10;
    }
};