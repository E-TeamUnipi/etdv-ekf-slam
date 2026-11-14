#include "FrenetPath.hpp"

using namespace Frenet;

// ============================================================================
// CubicSpline Implementation
// ============================================================================

void CubicSpline::build(const Eigen::VectorXd& x, const Eigen::VectorXd& y) {
    n_ = x.size() - 1;
    x_ = x;
    
    if (n_ < 1) {
        throw std::invalid_argument("Need at least 2 points for spline");
    }
    
    a_ = y;
    b_ = Eigen::VectorXd::Zero(n_ + 1);
    c_ = Eigen::VectorXd::Zero(n_ + 1);
    d_ = Eigen::VectorXd::Zero(n_ + 1);
    
    if (n_ == 1) {
        // Linear interpolation for 2 points
        double h = x_(1) - x_(0);
        b_(0) = (y(1) - y(0)) / h;
        return;
    }
    
    // Build tridiagonal system for natural cubic spline
    Eigen::VectorXd h(n_);
    for (int i = 0; i < n_; i++) {
        h(i) = x_(i + 1) - x_(i);
    }
    
    Eigen::VectorXd alpha(n_);
    for (int i = 1; i < n_; i++) {
        alpha(i) = 3.0 * ((a_(i + 1) - a_(i)) / h(i) - (a_(i) - a_(i - 1)) / h(i - 1));
    }
    
    // Solve tridiagonal system (Thomas algorithm)
    Eigen::VectorXd l(n_ + 1);
    Eigen::VectorXd mu(n_ + 1);
    Eigen::VectorXd z(n_ + 1);
    
    l(0) = 1.0;
    mu(0) = 0.0;
    z(0) = 0.0;
    
    for (int i = 1; i < n_; i++) {
        l(i) = 2.0 * (x_(i + 1) - x_(i - 1)) - h(i - 1) * mu(i - 1);
        mu(i) = h(i) / l(i);
        z(i) = (alpha(i) - h(i - 1) * z(i - 1)) / l(i);
    }
    
    l(n_) = 1.0;
    z(n_) = 0.0;
    c_(n_) = 0.0;
    
    // Back substitution
    for (int j = n_ - 1; j >= 0; j--) {
        c_(j) = z(j) - mu(j) * c_(j + 1);
        b_(j) = (a_(j + 1) - a_(j)) / h(j) - h(j) * (c_(j + 1) + 2.0 * c_(j)) / 3.0;
        d_(j) = (c_(j + 1) - c_(j)) / (3.0 * h(j));
    }
}

int CubicSpline::findSegment(double t) const {
    if (t <= x_(0)) return 0;
    if (t >= x_(n_)) return n_ - 1;
    
    // Binary search
    int left = 0;
    int right = n_;
    
    while (right - left > 1) {
        int mid = (left + right) / 2;
        if (x_(mid) <= t) {
            left = mid;
        } else {
            right = mid;
        }
    }
    
    return left;
}

double CubicSpline::operator()(double t) const {
    int i = findSegment(t);
    double dx = t - x_(i);
    
    return a_(i) + b_(i) * dx + c_(i) * dx * dx + d_(i) * dx * dx * dx;
}

double CubicSpline::derivative(double t) const {
    int i = findSegment(t);
    double dx = t - x_(i);
    
    return b_(i) + 2.0 * c_(i) * dx + 3.0 * d_(i) * dx * dx;
}

double CubicSpline::secondDerivative(double t) const {
    int i = findSegment(t);
    double dx = t - x_(i);
    
    return 2.0 * c_(i) + 6.0 * d_(i) * dx;
}

// ============================================================================
// FrenetPath Implementation
// ============================================================================

FrenetPath::FrenetPath(const Eigen::VectorXd& x, const Eigen::VectorXd& y)
    : x_(x), y_(y), path_size_(x.size()), last_idx_(0) {
    // Calculate path properties
    calculateHeadings();
    calculateCurvatures();
    calculateArcLengths();
    path_length_ = s_(path_size_ - 1);
    
    // Build splines for smooth interpolation
    buildSplines();
}

FrenetPath::~FrenetPath() = default;

FrenetPath::FrenetPath(const FrenetPath& other)
    : x_(other.x_), y_(other.y_), headings_(other.headings_),
      curvatures_(other.curvatures_), s_(other.s_),
      spline_x_(other.spline_x_), spline_y_(other.spline_y_),
      path_size_(other.path_size_), path_length_(other.path_length_), last_idx_(0) {
}

FrenetPath& FrenetPath::operator=(const FrenetPath& other) {
    if (this != &other) {
        x_ = other.x_;
        y_ = other.y_;
        headings_ = other.headings_;
        curvatures_ = other.curvatures_;
        s_ = other.s_;
        spline_x_ = other.spline_x_;
        spline_y_ = other.spline_y_;
        path_size_ = other.path_size_;
        path_length_ = other.path_length_;
        last_idx_ = 0;
    }
    return *this;
}

FrenetPath::FrenetPath(FrenetPath&& other) noexcept
    : x_(std::move(other.x_)), y_(std::move(other.y_)), 
      headings_(std::move(other.headings_)), curvatures_(std::move(other.curvatures_)),
      s_(std::move(other.s_)),
      spline_x_(std::move(other.spline_x_)), spline_y_(std::move(other.spline_y_)),
      path_size_(other.path_size_), path_length_(other.path_length_), last_idx_(0) {
}

FrenetPath& FrenetPath::operator=(FrenetPath&& other) noexcept {
    if (this != &other) {
        x_ = std::move(other.x_);
        y_ = std::move(other.y_);
        headings_ = std::move(other.headings_);
        curvatures_ = std::move(other.curvatures_);
        s_ = std::move(other.s_);
        spline_x_ = std::move(other.spline_x_);
        spline_y_ = std::move(other.spline_y_);
        path_size_ = other.path_size_;
        path_length_ = other.path_length_;
        last_idx_ = 0;
    }
    return *this;
}

void FrenetPath::calculateHeadings() {
    headings_ = Eigen::VectorXd(path_size_);
    
    if (path_size_ > 1) {
        dx_ = Eigen::VectorXd::Zero(path_size_);
        dy_ = Eigen::VectorXd::Zero(path_size_);
        
        // For interior points (use central difference)
        for (size_t i = 1; i < path_size_ - 1; i++) {
            dx_(i) = (x_(i + 1) - x_(i - 1)) * 0.5;
            dy_(i) = (y_(i + 1) - y_(i - 1)) * 0.5;
        }
        
        // Edge cases
        if (path_size_ >= 2) {
            dx_(0) = x_(1) - x_(0);
            dy_(0) = y_(1) - y_(0);
            
            dx_(path_size_ - 1) = x_(path_size_ - 1) - x_(path_size_ - 2);
            dy_(path_size_ - 1) = y_(path_size_ - 1) - y_(path_size_ - 2);
        }
        
        for (size_t i = 0; i < path_size_; i++) {
            headings_(i) = std::atan2(dy_(i), dx_(i));
        }
    } else {
        headings_(0) = 0.0;
    }
}

void FrenetPath::calculateCurvatures() {
    curvatures_ = Eigen::VectorXd::Zero(path_size_);
    
    if (path_size_ < 3) {
        return; 
    }
    
    Eigen::VectorXd ddx = Eigen::VectorXd::Zero(path_size_);
    Eigen::VectorXd ddy = Eigen::VectorXd::Zero(path_size_);
    
    for (size_t i = 1; i < path_size_ - 1; i++) {
        ddx(i) = (dx_(i + 1) - dx_(i - 1)) * 0.5;
        ddy(i) = (dy_(i + 1) - dy_(i - 1)) * 0.5;
    }
    
    ddx(0) = dx_(1) - dx_(0);
    ddy(0) = dy_(1) - dy_(0);
    ddx(path_size_ - 1) = dx_(path_size_ - 1) - dx_(path_size_ - 2);
    ddy(path_size_ - 1) = dy_(path_size_ - 1) - dy_(path_size_ - 2);
    
    static const double EPSILON = 1e-10;
    for (size_t i = 0; i < path_size_; i++) {
        double numerator = dx_(i) * ddy(i) - dy_(i) * ddx(i);
        double denominator = std::pow(dx_(i) * dx_(i) + dy_(i) * dy_(i), 1.5);
        
        if (std::abs(denominator) > EPSILON) {
            curvatures_(i) = numerator / denominator;
        }
    }
}

void FrenetPath::calculateArcLengths() {
    s_ = Eigen::VectorXd::Zero(path_size_);
    
    for (size_t i = 1; i < path_size_; i++) {
        double dx = x_(i) - x_(i-1);
        double dy = y_(i) - y_(i-1);
        s_(i) = s_(i-1) + std::sqrt(dx*dx + dy*dy);
    }
}

void FrenetPath::buildSplines() {
    if (path_size_ < 2) {
        throw std::invalid_argument("Need at least 2 points to build splines");
    }
    
    // Build splines using arc length as the parameter
    spline_x_.build(s_, x_);
    spline_y_.build(s_, y_);
}

std::tuple<double, double, double, int, double>
FrenetPath::cartesianToFrenet(double x, double y, double psi) const
{
    constexpr double EPS = 1e-9;

    /* ============================================================
     * 1. FIND CLOSEST DISCRETE POINT (WITH LOCAL WINDOW)
     * ============================================================ */
    const int search_window = 20;
    int start_idx = std::max(0, last_idx_ - search_window);
    int end_idx   = std::min(static_cast<int>(path_size_) - 1,
                             last_idx_ + search_window);

    int best_idx = start_idx;
    double min_dist2 = std::numeric_limits<double>::max();

    for (int i = start_idx; i <= end_idx; ++i) {
        double dx = x_(i) - x;
        double dy = y_(i) - y;
        double d2 = dx * dx + dy * dy;

        if (d2 < min_dist2) {
            min_dist2 = d2;
            best_idx = i;
        }
    }

    // Global fallback if windowed search hits boundary
    if (best_idx == start_idx || best_idx == end_idx) {
        for (int i = 0; i < static_cast<int>(path_size_); ++i) {
            double dx = x_(i) - x;
            double dy = y_(i) - y;
            double d2 = dx * dx + dy * dy;

            if (d2 < min_dist2) {
                min_dist2 = d2;
                best_idx = i;
            }
        }
    }

    last_idx_ = best_idx;

    /* ============================================================
     * 2. PROJECT ONTO THE BEST ADJACENT SEGMENT
     * ============================================================ */
    double s_best = s_(best_idx);
    double x_proj = x_(best_idx);
    double y_proj = y_(best_idx);

    auto trySegment = [&](int i0, int i1)
    {
        double dxs = x_(i1) - x_(i0);
        double dys = y_(i1) - y_(i0);
        double len2 = dxs * dxs + dys * dys;

        if (len2 < EPS) return;

        double dxp = x - x_(i0);
        double dyp = y - y_(i0);

        double t = (dxp * dxs + dyp * dys) / len2;
        t = std::clamp(t, 0.0, 1.0);

        double xp = x_(i0) + t * dxs;
        double yp = y_(i0) + t * dys;

        double dx = x - xp;
        double dy = y - yp;
        double d2 = dx * dx + dy * dy;

        if (d2 < min_dist2) {
            min_dist2 = d2;
            x_proj = xp;
            y_proj = yp;
            s_best = s_(i0) + t * (s_(i1) - s_(i0));
            best_idx = i0;
        }
    };

    if (best_idx > 0)
        trySegment(best_idx - 1, best_idx);

    if (best_idx < static_cast<int>(path_size_) - 1)
        trySegment(best_idx, best_idx + 1);

    /* ============================================================
     * 3. FINAL FRENET COORDINATES
     * ============================================================ */
    double pathHeading = headings_(best_idx);

    // Exact orthogonal signed distance
    double dx = x - x_proj;
    double dy = y - y_proj;

    double d = -std::sin(pathHeading) * dx
               + std::cos(pathHeading) * dy;

    // Heading error
    double thetaE = normalizeAngle(psi - pathHeading);

    // Curvature (sample-aligned but stable)
    double curvature = curvatures_(best_idx);

    return std::make_tuple(
        s_best,     // exact arc-length
        d,          // exact lateral offset
        thetaE,     // heading error
        best_idx,   // reference index
        curvature   // curvature
    );
}


std::tuple<double, double, double> FrenetPath::frenetToCartesian(
    double s, double d, double theta_e) const {
    
    auto [pathX, pathY, pathHeading, curvature, t] = getInterpolatedReferencePoint(s);
    
    double x = pathX - d * std::sin(pathHeading);
    double y = pathY + d * std::cos(pathHeading);
    double psi = normalizeAngle(pathHeading + theta_e);
    
    return std::make_tuple(x, y, psi);
}

std::tuple<double, double, double, double> FrenetPath::getReferencePoint(double s) const {
    int idx = findSegmentIndex(s);
    
    double x = x_(idx);
    double y = y_(idx);
    double psi = headings_(idx);
    double curvature = curvatures_(idx);
    
    return std::make_tuple(x, y, psi, curvature);
}

int FrenetPath::findSegmentIndex(double s) const {
    if (s <= 0.0) return 0;
    if (s >= path_length_) return static_cast<int>(path_size_) - 1;
    
    if (last_idx_ > 0 && last_idx_ < static_cast<int>(path_size_) - 1) {
        if (s_(last_idx_) <= s && s < s_(last_idx_ + 1)) {
            return last_idx_;
        }
    }
    
    int left = 0;
    int right = static_cast<int>(path_size_) - 1;
    
    while (left <= right) {
        int mid = left + (right - left) / 2;
        
        if (s_(mid) <= s && (mid == static_cast<int>(path_size_) - 1 || s < s_(mid + 1))) {
            last_idx_ = mid;
            return mid;
        }
        
        if (s_(mid) < s) {
            left = mid + 1;
        } else {
            right = mid - 1;
        }
    }
    
    return std::max(0, std::min(static_cast<int>(path_size_) - 1, left));
}

std::tuple<double, double, double, double, double> FrenetPath::getInterpolatedReferencePoint(
    double s) const {
    
    // Handle edge cases
    if (s <= 0.0) {
        return std::make_tuple(x_(0), y_(0), headings_(0), curvatures_(0), 0.0);
    }
    if (s >= path_length_) {
        int last_idx = static_cast<int>(path_size_) - 1;
        return std::make_tuple(x_(last_idx), y_(last_idx), headings_(last_idx), 
                              curvatures_(last_idx), 1.0);
    }
    
    // Use splines to interpolate position
    double pathX = spline_x_(s);
    double pathY = spline_y_(s);
    
    // Calculate heading from spline derivatives
    double dx = spline_x_.derivative(s);
    double dy = spline_y_.derivative(s);
    double pathHeading = std::atan2(dy, dx);
    
    // Calculate curvature from spline second derivatives
    double ddx = spline_x_.secondDerivative(s);
    double ddy = spline_y_.secondDerivative(s);
    
    double numerator = dx * ddy - dy * ddx;
    double denominator = std::pow(dx * dx + dy * dy, 1.5);
    
    static const double EPSILON = 1e-10;
    double curvature = 0.0;
    if (std::abs(denominator) > EPSILON) {
        curvature = numerator / denominator;
    }
    
    // Calculate interpolation parameter t for compatibility
    int idx = findSegmentIndex(s);
    double t = 0.0;
    if (idx < static_cast<int>(path_size_) - 1) {
        double segment_length = s_(idx + 1) - s_(idx);
        if (segment_length > EPSILON) {
            t = (s - s_(idx)) / segment_length;
            t = std::max(0.0, std::min(1.0, t));
        }
    } else {
        t = 1.0;
    }
    
    return std::make_tuple(pathX, pathY, pathHeading, curvature, t);
}

int FrenetPath::getPathSize() const {
    return path_size_;
}

double FrenetPath::getHeading(int i) const {
    return headings_(i);
}

double FrenetPath::getCurvature(int i) const {
    return curvatures_(i);
}

double FrenetPath::getPathLength() const {
    return path_length_;
}