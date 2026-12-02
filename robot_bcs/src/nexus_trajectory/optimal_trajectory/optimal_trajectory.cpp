#include "optimal_trajectory.h"
#include <limits>
#include <iostream>
#include <fstream>

using namespace Eigen;
using namespace std;

namespace optimal_trajectory
{

    const double OptimalTrajectory::eps = 0.000001;

    static double squared(double d)
    {
        return d * d;
    }

    // http://www.roboticsproceedings.org/rss08/p27.pdf
    // https://github.com/tobiaskunz/trajectories
    OptimalTrajectory::OptimalTrajectory(const Path &path, const VectorXd &maxVelocity, const VectorXd &maxAcceleration, double timeStep) : path(path),
                                                                                                                                            maxVelocity(maxVelocity),
                                                                                                                                            maxAcceleration(maxAcceleration),
                                                                                                                                            n(maxVelocity.size()),
                                                                                                                                            valid(true),
                                                                                                                                            timeStep(timeStep),
                                                                                                                                            cachedTime(numeric_limits<double>::max())
    {

        double path_v = 0;

        // push first step as 0, 0 (s, and s_dot)
        // TODO what if we place initial velocity magnitude here as well
        trajectory.push_back(TrajectoryStep(0.0, path_v));

        // get maximum alowable acceleration at pathPos 0, pathVel is 0 (non-consequential in the case of linear path segments)
        // TODO what if we place initial velocity magnitude here as well
        double afterAcceleration = getMinMaxPathAcceleration(0.0, path_v, true);

        // STEP 1 of Algorithm, integrate forward with maximum acceleration
        while (valid && !integrateForward(trajectory, afterAcceleration) && valid)
        {

            // STEP 4 of Algorithm -> Search along the combined limit curve for the next switching point.

            double beforeAcceleration;
            TrajectoryStep switchingPoint;
            if (getNextSwitchingPoint(trajectory.back().pathPos, switchingPoint, beforeAcceleration, afterAcceleration))
            {
                break;
            }
            // Continue from the switching point and go to step 5
            // Step 5 of algorithm
            integrateBackward(trajectory, switchingPoint.pathPos, switchingPoint.pathVel, beforeAcceleration);
        }

        if (valid)
        {
            double path_v;
            path_v = 0;

            double beforeAcceleration = getMinMaxPathAcceleration(path.getLength(), path_v, false);
            integrateBackward(trajectory, path.getLength(), path_v, beforeAcceleration);
        }

        if (valid)
        {
            // calculate timing
            list<TrajectoryStep>::iterator previous = trajectory.begin();
            list<TrajectoryStep>::iterator it = previous;
            it->time = 0.0;
            it++;

            while (it != trajectory.end())
            {

                it->time = previous->time + (it->pathPos - previous->pathPos) / ((it->pathVel + previous->pathVel) / 2.0);
                if (std::isnan(it->time))
                {
                    valid = false;
                    return;
                }
                previous = it;

                it++;
            }
        }
    }

    OptimalTrajectory::~OptimalTrajectory(void)
    {
    }

    void OptimalTrajectory::outputPhasePlaneTrajectory() const
    {
        ofstream file1("maxVelocity.txt");
        const double stepSize = path.getLength() / 100000.0;
        for (double s = 0.0; s < path.getLength(); s += stepSize)
        {
            double maxVelocity = getAccelerationMaxPathVelocity(s);
            if (maxVelocity == numeric_limits<double>::infinity())
                maxVelocity = 10.0;
            file1 << s << "  " << maxVelocity << "  " << getVelocityMaxPathVelocity(s) << '\n';
        }
        file1.close();

        ofstream file2("trajectory.txt");
        for (list<TrajectoryStep>::const_iterator it = trajectory.begin(); it != trajectory.end(); it++)
        {
            file2 << it->pathPos << "  " << it->pathVel << '\n';
        }
        for (list<TrajectoryStep>::const_iterator it = endTrajectory.begin(); it != endTrajectory.end(); it++)
        {
            file2 << it->pathPos << "  " << it->pathVel << '\n';
        }
        file2.close();
    }

    // returns true if end of path is reached.
    bool OptimalTrajectory::getNextSwitchingPoint(double pathPos, TrajectoryStep &nextSwitchingPoint, double &beforeAcceleration, double &afterAcceleration)
    {
        TrajectoryStep accelerationSwitchingPoint(pathPos, 0.0);
        double accelerationBeforeAcceleration, accelerationAfterAcceleration;
        bool accelerationReachedEnd;
        do
        {
            accelerationReachedEnd = getNextAccelerationSwitchingPoint(accelerationSwitchingPoint.pathPos, accelerationSwitchingPoint, accelerationBeforeAcceleration, accelerationAfterAcceleration);
            double test = getVelocityMaxPathVelocity(accelerationSwitchingPoint.pathPos);
        } while (!accelerationReachedEnd && accelerationSwitchingPoint.pathVel > getVelocityMaxPathVelocity(accelerationSwitchingPoint.pathPos));

        TrajectoryStep velocitySwitchingPoint(pathPos, 0.0);
        double velocityBeforeAcceleration, velocityAfterAcceleration;
        bool velocityReachedEnd;
        do
        {
            velocityReachedEnd = getNextVelocitySwitchingPoint(velocitySwitchingPoint.pathPos, velocitySwitchingPoint, velocityBeforeAcceleration, velocityAfterAcceleration);
        } while (!velocityReachedEnd && velocitySwitchingPoint.pathPos <= accelerationSwitchingPoint.pathPos && (velocitySwitchingPoint.pathVel > getAccelerationMaxPathVelocity(velocitySwitchingPoint.pathPos - eps) || velocitySwitchingPoint.pathVel > getAccelerationMaxPathVelocity(velocitySwitchingPoint.pathPos + eps)));

        if (accelerationReachedEnd && velocityReachedEnd)
        {
            return true;
        }
        else if (!accelerationReachedEnd && (velocityReachedEnd || accelerationSwitchingPoint.pathPos <= velocitySwitchingPoint.pathPos))
        {
            nextSwitchingPoint = accelerationSwitchingPoint;
            beforeAcceleration = accelerationBeforeAcceleration;
            afterAcceleration = accelerationAfterAcceleration;
            return false;
        }
        else
        {
            nextSwitchingPoint = velocitySwitchingPoint;
            beforeAcceleration = velocityBeforeAcceleration;
            afterAcceleration = velocityAfterAcceleration;
            return false;
        }
    }

    bool OptimalTrajectory::getNextAccelerationSwitchingPoint(double pathPos, TrajectoryStep &nextSwitchingPoint, double &beforeAcceleration, double &afterAcceleration)
    {
        double switchingPathPos = pathPos;
        double switchingPathVel;
        while (true)
        {
            bool discontinuity;
            switchingPathPos = path.getNextSwitchingPoint(switchingPathPos, discontinuity);

            if (switchingPathPos > path.getLength() - eps)
            {
                return true;
            }

            if (discontinuity)
            {
                const double beforePathVel = getAccelerationMaxPathVelocity(switchingPathPos - eps);
                const double afterPathVel = getAccelerationMaxPathVelocity(switchingPathPos + eps);
                switchingPathVel = min(beforePathVel, afterPathVel);
                beforeAcceleration = getMinMaxPathAcceleration(switchingPathPos - eps, switchingPathVel, false);
                afterAcceleration = getMinMaxPathAcceleration(switchingPathPos + eps, switchingPathVel, true);

                if ((beforePathVel > afterPathVel || getMinMaxPhaseSlope(switchingPathPos - eps, switchingPathVel, false) > getAccelerationMaxPathVelocityDeriv(switchingPathPos - 2.0 * eps)) && (beforePathVel < afterPathVel || getMinMaxPhaseSlope(switchingPathPos + eps, switchingPathVel, true) < getAccelerationMaxPathVelocityDeriv(switchingPathPos + 2.0 * eps)))
                {
                    break;
                }
            }
            else
            {
                switchingPathVel = getAccelerationMaxPathVelocity(switchingPathPos);
                beforeAcceleration = 0.0;
                afterAcceleration = 0.0;

                if (getAccelerationMaxPathVelocityDeriv(switchingPathPos - eps) < 0.0 && getAccelerationMaxPathVelocityDeriv(switchingPathPos + eps) > 0.0)
                {
                    break;
                }
            }
        }

        nextSwitchingPoint = TrajectoryStep(switchingPathPos, switchingPathVel);
        return false;
    }

    bool OptimalTrajectory::getNextVelocitySwitchingPoint(double pathPos, TrajectoryStep &nextSwitchingPoint, double &beforeAcceleration, double &afterAcceleration)
    {
        const double stepSize = 0.001;
        const double accuracy = 0.000001;

        bool start = false;
        pathPos -= stepSize;
        do
        {
            pathPos += stepSize;

            if (getMinMaxPhaseSlope(pathPos, getVelocityMaxPathVelocity(pathPos), false) >= getVelocityMaxPathVelocityDeriv(pathPos))
            {
                start = true;
            }
        } while ((!start || getMinMaxPhaseSlope(pathPos, getVelocityMaxPathVelocity(pathPos), false) > getVelocityMaxPathVelocityDeriv(pathPos)) && pathPos < path.getLength());

        if (pathPos >= path.getLength())
        {
            return true; // end of trajectory reached
        }

        double beforePathPos = pathPos - stepSize;
        double afterPathPos = pathPos;
        while (afterPathPos - beforePathPos > accuracy)
        {
            pathPos = (beforePathPos + afterPathPos) / 2.0;
            if (getMinMaxPhaseSlope(pathPos, getVelocityMaxPathVelocity(pathPos), false) > getVelocityMaxPathVelocityDeriv(pathPos))
            {
                beforePathPos = pathPos;
            }
            else
            {
                afterPathPos = pathPos;
            }
        }

        beforeAcceleration = getMinMaxPathAcceleration(beforePathPos, getVelocityMaxPathVelocity(beforePathPos), false);
        afterAcceleration = getMinMaxPathAcceleration(afterPathPos, getVelocityMaxPathVelocity(afterPathPos), true);
        nextSwitchingPoint = TrajectoryStep(afterPathPos, getVelocityMaxPathVelocity(afterPathPos));
        return false;
    }

    // returns true if end of path is reached
    bool OptimalTrajectory::integrateForward(list<TrajectoryStep> &trajectory, double acceleration)
    {

        // get the most recent path position and velocity
        double pathPos = trajectory.back().pathPos;
        double pathVel = trajectory.back().pathVel;

        // get all switching points so far
        // in the case of linear segment path, switchingPoints is num_segments - 1 size at the start,
        // with length at end of each segment being the switching point
        list<pair<double, bool>> switchingPoints = path.getSwitchingPoints();

        // point at first switching point
        list<pair<double, bool>>::iterator nextDiscontinuity = switchingPoints.begin();

        while (true)
        {
            // go through swithcing points until we get the most recent one OR we are at the end of hte list
            //(in our case nextDiscontinuity->second is true for all sps at start of algorithm)
            while (nextDiscontinuity != switchingPoints.end() && (nextDiscontinuity->first <= pathPos || !nextDiscontinuity->second))
            {
                nextDiscontinuity++;
            }

            // save most recent path pos and vel
            double oldPathPos = pathPos;
            double oldPathVel = pathVel;

            // project velocity forward with input acceleration
            pathVel += timeStep * acceleration;
            // project position forward with velocities (old and new)
            pathPos += timeStep * 0.5 * (oldPathVel + pathVel);

            // if we are not at the end of the list AND pathpos has crossed the switching point after it was projected
            // rescale path vel so that it does not go past the sp
            // set path pos at the sp
            if (nextDiscontinuity != switchingPoints.end() && pathPos > nextDiscontinuity->first)
            {
                pathVel = oldPathVel + (nextDiscontinuity->first - oldPathPos) * (pathVel - oldPathVel) / (pathPos - oldPathPos);
                pathPos = nextDiscontinuity->first;
            }

            // if the pathPos is > the full path length
            // push back this position and vel to the trajectory, and return
            if (pathPos > path.getLength())
            { // Go to STEP 5 of algorithm
                trajectory.push_back(TrajectoryStep(pathPos, pathVel));
                return true;
            }
            else if (pathVel < 0.0)
            {
                valid = false;
                cout << "error" << '\n';
                return true;
            }

            // if pathVel projected is greater that maximum
            // and getMinMaxPhaseSlope at old path pos (negative value) <= 0 (always will be the case for us)
            // because getVelocityMaxPathVelocity is > 0
            // getVelocityMaxPathVelocityDeriv is 0 for linear segment path, because no curvature
            // so really, this caps the path Vel if it exceed maximum allowable
            if (pathVel > getVelocityMaxPathVelocity(pathPos) && getMinMaxPhaseSlope(oldPathPos, getVelocityMaxPathVelocity(oldPathPos), false) <= getVelocityMaxPathVelocityDeriv(oldPathPos))
            {
                pathVel = getVelocityMaxPathVelocity(pathPos);
            }

            // push back new path position and path velocity
            trajectory.push_back(TrajectoryStep(pathPos, pathVel));

            // get maximum positive acceleration at this pathPos. recall pathVel has no bearing in the case of no curvature
            acceleration = getMinMaxPathAcceleration(pathPos, pathVel, true);

            // pathVel > getAccelerationMaxPathVelocity(pathPos) will be false because getAccelerationMaxPathVelocity(pathPos) will be infinite
            // pathVel > getVelocityMaxPathVelocity(pathPos) will be false if pathVel has been capped
            if (pathVel > getAccelerationMaxPathVelocity(pathPos) || pathVel > getVelocityMaxPathVelocity(pathPos))
            {
                // find more accurate intersection with max-velocity curve using bisection
                TrajectoryStep overshoot = trajectory.back();
                trajectory.pop_back();
                double before = trajectory.back().pathPos;
                double beforePathVel = trajectory.back().pathVel;
                double after = overshoot.pathPos;
                double afterPathVel = overshoot.pathVel;
                while (after - before > eps)
                {
                    const double midpoint = 0.5 * (before + after);
                    double midpointPathVel = 0.5 * (beforePathVel + afterPathVel);

                    if (midpointPathVel > getVelocityMaxPathVelocity(midpoint) && getMinMaxPhaseSlope(before, getVelocityMaxPathVelocity(before), false) <= getVelocityMaxPathVelocityDeriv(before))
                    {
                        midpointPathVel = getVelocityMaxPathVelocity(midpoint);
                    }

                    if (midpointPathVel > getAccelerationMaxPathVelocity(midpoint) || midpointPathVel > getVelocityMaxPathVelocity(midpoint))
                    {
                        after = midpoint;
                        afterPathVel = midpointPathVel;
                    }
                    else
                    {
                        before = midpoint;
                        beforePathVel = midpointPathVel;
                    }
                }
                trajectory.push_back(TrajectoryStep(before, beforePathVel));

                if (getAccelerationMaxPathVelocity(after) < getVelocityMaxPathVelocity(after))
                {
                    if (after > nextDiscontinuity->first)
                    {
                        return false; // Go to step 4
                    }
                    else if (getMinMaxPhaseSlope(trajectory.back().pathPos, trajectory.back().pathVel, true) > getAccelerationMaxPathVelocityDeriv(trajectory.back().pathPos))
                    {
                        return false; // Go to step 4
                    }
                }
                else
                {
                    if (getMinMaxPhaseSlope(trajectory.back().pathPos, trajectory.back().pathVel, false) > getVelocityMaxPathVelocityDeriv(trajectory.back().pathPos))
                    {
                        return false; // Go to step 4
                    }
                    // GO back to Step 2
                }
            }
        }
    }

    void OptimalTrajectory::integrateBackward(list<TrajectoryStep> &startTrajectory, double pathPos, double pathVel, double acceleration)
    {
        list<TrajectoryStep>::iterator start2 = startTrajectory.end();
        start2--;
        list<TrajectoryStep>::iterator start1 = start2;
        start1--;
        list<TrajectoryStep> trajectory;
        double slope;
        assert(start1->pathPos <= pathPos);

        while (start1 != startTrajectory.begin() || pathPos >= 0.0)
        {
            if (start1->pathPos <= pathPos)
            {
                trajectory.push_front(TrajectoryStep(pathPos, pathVel));
                pathVel -= timeStep * acceleration;
                pathPos -= timeStep * 0.5 * (pathVel + trajectory.front().pathVel);
                acceleration = getMinMaxPathAcceleration(pathPos, pathVel, false);
                slope = (trajectory.front().pathVel - pathVel) / (trajectory.front().pathPos - pathPos);

                if (pathVel < 0.0)
                {
                    valid = false;
                    std::cerr << "Error while integrating backward: Negative path velocity" << '\n';
                    endTrajectory = trajectory;
                    return;
                }
            }
            else
            {
                start1--;
                start2--;
            }

            // check for intersection between current start trajectory and backward trajectory segments
            const double startSlope = (start2->pathVel - start1->pathVel) / (start2->pathPos - start1->pathPos);
            const double intersectionPathPos = (start1->pathVel - pathVel + slope * pathPos - startSlope * start1->pathPos) / (slope - startSlope);
            if (max(start1->pathPos, pathPos) - eps <= intersectionPathPos && intersectionPathPos <= eps + min(start2->pathPos, trajectory.front().pathPos))
            {
                const double intersectionPathVel = start1->pathVel + startSlope * (intersectionPathPos - start1->pathPos);
                startTrajectory.erase(start2, startTrajectory.end());
                startTrajectory.push_back(TrajectoryStep(intersectionPathPos, intersectionPathVel));
                startTrajectory.splice(startTrajectory.end(), trajectory);
                return;
            }
        }

        valid = false;
        cout << "Error while integrating backward: Did not hit start trajectory" << '\n';
        endTrajectory = trajectory;
    }

    /*
    this returns s_doubledot min(s,  ̇s) or max(s,  ̇s) (max flag used to indicate)
    */

    double OptimalTrajectory::getMinMaxPathAcceleration(double pathPos, double pathVel, bool max)
    {
        /*
        for linear segment path, curvature is 0
        */
        VectorXd configDeriv = path.getTangent(pathPos);
        VectorXd configDeriv2 = path.getCurvature(pathPos);
        double factor = max ? 1.0 : -1.0;
        double maxPathAcceleration = numeric_limits<double>::max();
        for (unsigned int i = 0; i < n; i++)
        {
            if (configDeriv[i] != 0.0)
            {
                maxPathAcceleration = min(maxPathAcceleration,
                                          maxAcceleration[i] / abs(configDeriv[i]) - factor * configDeriv2[i] * pathVel * pathVel / configDeriv[i]);
            }
        }
        return factor * maxPathAcceleration;
    }

    /*
    returns ratio of max or min acceleration and path velotiy, used in step 3 of algorithm (max flag used to indicate max or min)
    */
    double OptimalTrajectory::getMinMaxPhaseSlope(double pathPos, double pathVel, bool max)
    {
        return getMinMaxPathAcceleration(pathPos, pathVel, max) / pathVel;
    }

    /*
    this corresponds to "Joint Acceleration Limits" constraints on velocity
    this will return numeric_limits<double>::infinity() in the case of linear segment path
    */
    double OptimalTrajectory::getAccelerationMaxPathVelocity(double pathPos) const
    {
        double maxPathVelocity = numeric_limits<double>::infinity();
        const VectorXd configDeriv = path.getTangent(pathPos);
        const VectorXd configDeriv2 = path.getCurvature(pathPos);
        for (unsigned int i = 0; i < n; i++)
        {
            if (configDeriv[i] != 0.0)
            {
                for (unsigned int j = i + 1; j < n; j++)
                {
                    if (configDeriv[j] != 0.0)
                    {
                        double A_ij = configDeriv2[i] / configDeriv[i] - configDeriv2[j] / configDeriv[j]; // this will be 0 in the no curvature case
                        if (A_ij != 0.0)
                        {
                            maxPathVelocity = min(maxPathVelocity,
                                                  sqrt((maxAcceleration[i] / abs(configDeriv[i]) + maxAcceleration[j] / abs(configDeriv[j])) / abs(A_ij)));
                        }
                    }
                }
            }
            else if (configDeriv2[i] != 0.0)
            {
                maxPathVelocity = min(maxPathVelocity, sqrt(maxAcceleration[i] / abs(configDeriv2[i])));
            }
        }
        return maxPathVelocity;
    }

    /*
    This corresponds to "Joint Velocity Limits" constraints on velocity
    get maximum possible velocity (minimum accross joints), at the path position
    the velocity is scaled by the magnitude of the tangent componenet for that joint
    */

    double OptimalTrajectory::getVelocityMaxPathVelocity(double pathPos) const
    {
        const VectorXd tangent = path.getTangent(pathPos);
        double maxPathVelocity = numeric_limits<double>::max();
        for (unsigned int i = 0; i < n; i++)
        {
            maxPathVelocity = min(maxPathVelocity, maxVelocity[i] / abs(tangent[i]));
        }
        return maxPathVelocity;
    }

    double OptimalTrajectory::getAccelerationMaxPathVelocityDeriv(double pathPos)
    {
        return (getAccelerationMaxPathVelocity(pathPos + eps) - getAccelerationMaxPathVelocity(pathPos - eps)) / (2.0 * eps);
    }

    // TODO raise issue on git
    double OptimalTrajectory::getVelocityMaxPathVelocityDeriv(double pathPos)
    {
        const VectorXd tangent = path.getTangent(pathPos);
        double maxPathVelocity = numeric_limits<double>::max();
        unsigned int activeConstraint;

        bool found = false;

        for (unsigned int i = 0; i < n; i++)
        {
            const double thisMaxPathVelocity = maxVelocity[i] / abs(tangent[i]);
            if (thisMaxPathVelocity < maxPathVelocity)
            {
                maxPathVelocity = thisMaxPathVelocity;
                activeConstraint = i;
                found = true;
            }
        }

        if (!found)
        {
            throw std::runtime_error("Could not find active constraint!");
        }

        return -(maxVelocity[activeConstraint] * path.getCurvature(pathPos)[activeConstraint]) / (tangent[activeConstraint] * abs(tangent[activeConstraint]));
    }

    bool OptimalTrajectory::isValid() const
    {
        return valid;
    }

    double OptimalTrajectory::getDuration() const
    {
        return trajectory.back().time;
    }

    list<OptimalTrajectory::TrajectoryStep>::const_iterator OptimalTrajectory::getTrajectorySegment(double time) const
    {
        if (time >= trajectory.back().time)
        {
            list<TrajectoryStep>::const_iterator last = trajectory.end();
            last--;
            return last;
        }
        else
        {
            if (time < cachedTime)
            {
                cachedTrajectorySegment = trajectory.begin();
            }
            while (time >= cachedTrajectorySegment->time)
            {
                cachedTrajectorySegment++;
            }
            cachedTime = time;
            return cachedTrajectorySegment;
        }
    }

    VectorXd OptimalTrajectory::getPosition(double time) const
    {
        list<TrajectoryStep>::const_iterator it = getTrajectorySegment(time);
        list<TrajectoryStep>::const_iterator previous = it;
        previous--;

        double timeStep = it->time - previous->time;
        const double acceleration = 2.0 * (it->pathPos - previous->pathPos - timeStep * previous->pathVel) / (timeStep * timeStep);

        timeStep = time - previous->time;
        const double pathPos = previous->pathPos + timeStep * previous->pathVel + 0.5 * timeStep * timeStep * acceleration;

        return path.getConfig(pathPos);
    }

    VectorXd OptimalTrajectory::getVelocity(double time) const
    {
        list<TrajectoryStep>::const_iterator it = getTrajectorySegment(time);
        list<TrajectoryStep>::const_iterator previous = it;
        previous--;

        double timeStep = it->time - previous->time;
        const double acceleration = 2.0 * (it->pathPos - previous->pathPos - timeStep * previous->pathVel) / (timeStep * timeStep);

        timeStep = time - previous->time;
        const double pathPos = previous->pathPos + timeStep * previous->pathVel + 0.5 * timeStep * timeStep * acceleration;
        const double pathVel = previous->pathVel + timeStep * acceleration;

        return path.getTangent(pathPos) * pathVel;
    }

}