#ifndef FRENET_PATH_HPP
#define FRENET_PATH_HPP

#include <Eigen/Dense>
#include <tuple>
#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>

namespace Frenet {

    // Simple cubic spline class for 1D interpolation
    class CubicSpline {
        public:
        CubicSpline() = default;
        // Build spline from x and y data points
        void build(const Eigen::VectorXd& x, const Eigen::VectorXd& y);

        // Evaluate spline at point t
        double operator()(double t) const;

        // Evaluate first derivative at point t
        double derivative(double t) const;

        // Evaluate second derivative at point t
        double secondDerivative(double t) const;

        private:
        Eigen::VectorXd x_;  // Independent variable (e.g., arc length)
        Eigen::VectorXd a_;  // Spline coefficients
        Eigen::VectorXd b_;
        Eigen::VectorXd c_;
        Eigen::VectorXd d_;
        int n_;
        // Find the segment index for a given x value
        int findSegment(double t) const;

    };

    class FrenetPath {
        public:
        // Constructors
        FrenetPath(const Eigen::VectorXd& x, const Eigen::VectorXd& y);
        ~FrenetPath();
        // Copy constructor and assignment
        FrenetPath(const FrenetPath& other);
        FrenetPath& operator=(const FrenetPath& other);

        // Move constructor and assignment
        FrenetPath(FrenetPath&& other) noexcept;
        FrenetPath& operator=(FrenetPath&& other) noexcept;

        // Coordinate transformations
        std::tuple<double, double, double, int, double> cartesianToFrenet(
            double x, double y, double psi) const;

        std::tuple<double, double, double> frenetToCartesian(
            double s, double d, double theta_e) const;

        // Get reference point (non-interpolated)
        std::tuple<double, double, double, double> getReferencePoint(double s) const;

        // Get interpolated reference point using splines
        std::tuple<double, double, double, double, double> getInterpolatedReferencePoint(
            double s) const;

        // Getters
        int getPathSize() const;
        double getHeading(int i) const;
        double getCurvature(int i) const;
        double getPathLength() const;

        private:
        // Path data
        Eigen::VectorXd x_;
        Eigen::VectorXd y_;
        Eigen::VectorXd headings_;
        Eigen::VectorXd curvatures_;
        Eigen::VectorXd s_;  // Arc length
        Eigen::VectorXd dx_;
        Eigen::VectorXd dy_;
        // Splines for smooth interpolation
        CubicSpline spline_x_;
        CubicSpline spline_y_;

        size_t path_size_;
        double path_length_;
        mutable int last_idx_;

        // Helper methods
        void calculateHeadings();
        void calculateCurvatures();
        void calculateArcLengths();
        void buildSplines();
        int findSegmentIndex(double s) const;

        // Utility function
        static double normalizeAngle(double angle) {
            while (angle > M_PI) angle -= 2.0 * M_PI;
            while (angle < -M_PI) angle += 2.0 * M_PI;
            return angle;
        }

    };

} // namespace Frenet

#endif // FRENET_PATH_HPP