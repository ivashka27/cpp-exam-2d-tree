#include "primitives.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <ostream>
#include <queue>

Point::Point(double x, double y) : x_(x), y_(y) {}

double Point::x() const { return x_; }
double Point::y() const { return y_; }

double Point::distance(const Point& other) const {
    return std::hypot(x_ - other.x_, y_ - other.y_);
}

bool Point::operator<(const Point& other) const {
    return x_ < other.x_ || (x_ == other.x_ && y_ < other.y_);
}

bool Point::operator==(const Point& other) const {
    return x_ == other.x_ && y_ == other.y_;
}

bool Point::operator>(const Point& other) const { return other < *this; }
bool Point::operator<=(const Point& other) const { return !(other < *this); }
bool Point::operator>=(const Point& other) const { return !(*this < other); }
bool Point::operator!=(const Point& other) const { return !(*this == other); }

std::ostream& operator<<(std::ostream& out, const Point& p) {
    return out << p.x() << ' ' << p.y();
}

Rect::Rect(const Point& left_bottom, const Point& right_top)
    : lower_(left_bottom), upper_(right_top) {}

double Rect::xmin() const { return lower_.x(); }
double Rect::ymin() const { return lower_.y(); }
double Rect::xmax() const { return upper_.x(); }
double Rect::ymax() const { return upper_.y(); }

double Rect::distance(const Point& p) const {
    const Point closest(std::clamp(p.x(), xmin(), xmax()),
                        std::clamp(p.y(), ymin(), ymax()));
    return p.distance(closest);
}

bool Rect::contains(const Point& p) const {
    return xmin() <= p.x() && p.x() <= xmax()
        && ymin() <= p.y() && p.y() <= ymax();
}

bool Rect::intersects(const Rect& other) const {
    return xmin() <= other.xmax() && other.xmin() <= xmax()
        && ymin() <= other.ymax() && other.ymin() <= ymax();
}

namespace {
template<class Set>
void load_points(Set& points, const std::string& filename) {
    if (filename.empty()) {
        return;
    }
    std::ifstream input(filename);
    double x, y;
    while (input >> x >> y) {
        points.put(Point(x, y));
    }
}

template<class Set>
std::ostream& print_points(std::ostream& out, const Set& points) {
    for (const Point& p : points) {
        out << p << '\n';
    }
    return out;
}

// The farthest retained point is at the top of the heap.
class Neighbors {
public:
    Neighbors(const Point& query, std::size_t k) : query_(query), k_(k) {}

    void consider(const Point& p) {
        const double distance = query_.distance(p);
        if (heap_.size() < k_) {
            heap_.emplace(distance, p);
        } else if (distance < heap_.top().first) {
            heap_.pop();
            heap_.emplace(distance, p);
        }
    }

    bool can_skip(const Rect& region) const {
        return heap_.size() == k_ && region.distance(query_) > heap_.top().first;
    }

    std::vector<Point> take_points() {
        std::vector<Point> result;
        result.reserve(heap_.size());
        while (!heap_.empty()) {
            result.push_back(heap_.top().second);
            heap_.pop();
        }
        return result;
    }

private:
    Point query_;
    std::size_t k_;
    std::priority_queue<std::pair<double, Point>> heap_;
};
} // namespace

namespace rbtree {
PointSet::PointSet(const std::string& filename) {
    load_points(*this, filename);
}

bool PointSet::empty() const { return points_.empty(); }
std::size_t PointSet::size() const { return points_.size(); }
void PointSet::put(const Point& p) { points_.insert(p); }

bool PointSet::contains(const Point& p) const {
    return points_.find(p) != points_.end();
}

PointSet::iterator PointSet::begin() const {
    iterator it;
    it.current_ = points_.begin();
    return it;
}

PointSet::iterator PointSet::end() const {
    iterator it;
    it.current_ = points_.end();
    return it;
}

std::pair<PointSet::iterator, PointSet::iterator> PointSet::make_result(std::vector<Point> points) {
    iterator first;
    first.result_ = std::make_shared<const std::vector<Point>>(std::move(points));
    iterator last = first;
    last.position_ = first.result_->size();
    return {first, last};
}

std::pair<PointSet::iterator, PointSet::iterator> PointSet::range(const Rect& rect) const {
    std::vector<Point> result;
    for (const Point& p : points_) {
        if (rect.contains(p)) {
            result.push_back(p);
        }
    }
    return make_result(std::move(result));
}

std::optional<Point> PointSet::nearest(const Point& query) const {
    const auto [first, last] = nearest(query, 1);
    if (first == last) {
        return std::nullopt;
    }
    return *first;
}

std::pair<PointSet::iterator, PointSet::iterator>
PointSet::nearest(const Point& query, std::size_t k) const {
    if (k == 0) {
        return make_result({});
    }
    Neighbors best(query, k);
    for (const Point& p : points_) {
        best.consider(p);
    }
    return make_result(best.take_points());
}

std::ostream& operator<<(std::ostream& out, const PointSet& points) {
    return print_points(out, points);
}

PointSet::iterator::reference PointSet::iterator::operator*() const {
    return result_ ? (*result_)[position_] : *current_;
}

PointSet::iterator::pointer PointSet::iterator::operator->() const {
    return &**this;
}

PointSet::iterator& PointSet::iterator::operator++() {
    if (result_) {
        ++position_;
    } else {
        ++current_;
    }
    return *this;
}

PointSet::iterator PointSet::iterator::operator++(int) {
    iterator old = *this;
    ++*this;
    return old;
}

bool operator==(const PointSet::iterator& a, const PointSet::iterator& b) {
    if (a.result_ || b.result_) {
        return a.result_ == b.result_ && a.position_ == b.position_;
    }
    return a.current_ == b.current_;
}

bool operator!=(const PointSet::iterator& a, const PointSet::iterator& b) {
    return !(a == b);
}
} // namespace rbtree

namespace kdtree {
PointSet::PointSet(const std::string& filename) {
    load_points(*this, filename);
}

bool PointSet::empty() const { return nodes_.empty(); }
std::size_t PointSet::size() const { return nodes_.size(); }

bool PointSet::Node::goes_left(const Point& p) const {
    if (split_x) {
        return p < point;
    }
    return p.y() < point.y() || (p.y() == point.y() && p.x() < point.x());
}

Rect PointSet::Node::child_region(bool left_child) const {
    double x1 = region.xmin(), y1 = region.ymin();
    double x2 = region.xmax(), y2 = region.ymax();
    // Both regions include the split line because ties use the other axis.
    if (split_x) {
        if (left_child) {
            x2 = point.x();
        } else {
            x1 = point.x();
        }
    } else {
        if (left_child) {
            y2 = point.y();
        } else {
            y1 = point.y();
        }
    }
    return Rect(Point(x1, y1), Point(x2, y2));
}

void PointSet::put(const Point& p) {
    if (empty()) {
        const double inf = std::numeric_limits<double>::infinity();
        nodes_.push_back({p, Rect(Point(-inf, -inf), Point(inf, inf)), true, none});
        return;
    }
    std::size_t index = 0;
    while (true) {
        const Node& node = nodes_[index];
        if (node.point == p) {
            return;
        }
        const bool left = node.goes_left(p);
        const std::size_t child = left ? node.left : node.right;
        if (child != none) {
            index = child;
            continue;
        }

        const std::size_t added = nodes_.size();
        nodes_.push_back({p, node.child_region(left), !node.split_x, index});
        // push_back can relocate the vector, so look up the parent again.
        if (left) {
            nodes_[index].left = added;
        } else {
            nodes_[index].right = added;
        }
        return;
    }
}

bool PointSet::contains(const Point& p) const {
    std::size_t index = empty() ? none : 0;
    while (index != none) {
        const Node& node = nodes_[index];
        if (node.point == p) {
            return true;
        }
        index = node.goes_left(p) ? node.left : node.right;
    }
    return false;
}

PointSet::iterator PointSet::begin() const {
    iterator it;
    it.tree_ = this;
    it.position_ = empty() ? none : 0;
    return it;
}

PointSet::iterator PointSet::end() const {
    iterator it;
    it.tree_ = this;
    return it;
}

std::size_t PointSet::next(std::size_t index) const {
    const Node& node = nodes_[index];
    if (node.left != none) {
        return node.left;
    }
    if (node.right != none) {
        return node.right;
    }
    // Climb until there is an unvisited right subtree.
    while (nodes_[index].parent != none) {
        const std::size_t parent = nodes_[index].parent;
        if (nodes_[parent].left == index && nodes_[parent].right != none) {
            return nodes_[parent].right;
        }
        index = parent;
    }
    return none;
}

std::pair<PointSet::iterator, PointSet::iterator> PointSet::make_result(std::vector<Point> points) {
    iterator first;
    first.result_ = std::make_shared<const std::vector<Point>>(std::move(points));
    first.position_ = 0;
    iterator last = first;
    last.position_ = first.result_->size();
    return {first, last};
}

std::pair<PointSet::iterator, PointSet::iterator> PointSet::range(const Rect& rect) const {
    std::vector<Point> result;
    std::vector<std::size_t> stack;
    if (!empty()) {
        stack.push_back(0);
    }
    while (!stack.empty()) {
        const Node& node = nodes_[stack.back()];
        stack.pop_back();
        if (!rect.intersects(node.region)) {
            continue;
        }
        if (rect.contains(node.point)) {
            result.push_back(node.point);
        }
        if (node.right != none) {
            stack.push_back(node.right);
        }
        if (node.left != none) {
            stack.push_back(node.left);
        }
    }
    return make_result(std::move(result));
}

std::optional<Point> PointSet::nearest(const Point& query) const {
    const auto [first, last] = nearest(query, 1);
    if (first == last) {
        return std::nullopt;
    }
    return *first;
}

std::pair<PointSet::iterator, PointSet::iterator>
PointSet::nearest(const Point& query, std::size_t k) const {
    if (k == 0 || empty()) {
        return make_result({});
    }
    Neighbors best(query, k);
    std::vector<std::size_t> stack{0};
    while (!stack.empty()) {
        const Node& node = nodes_[stack.back()];
        stack.pop_back();
        // Check when popping: the nearer branch may have improved the bound.
        if (best.can_skip(node.region)) {
            continue;
        }
        best.consider(node.point);
        const bool left = node.goes_left(query);
        const std::size_t farther = left ? node.right : node.left;
        const std::size_t closer = left ? node.left : node.right;
        if (farther != none) {
            stack.push_back(farther);
        }
        if (closer != none) {
            stack.push_back(closer);
        }
    }
    return make_result(best.take_points());
}

std::ostream& operator<<(std::ostream& out, const PointSet& points) {
    return print_points(out, points);
}

PointSet::iterator::reference PointSet::iterator::operator*() const {
    return result_ ? (*result_)[position_] : tree_->nodes_[position_].point;
}

PointSet::iterator::pointer PointSet::iterator::operator->() const {
    return &**this;
}

PointSet::iterator& PointSet::iterator::operator++() {
    if (result_) {
        ++position_;
    } else {
        position_ = tree_->next(position_);
    }
    return *this;
}

PointSet::iterator PointSet::iterator::operator++(int) {
    iterator old = *this;
    ++*this;
    return old;
}

bool operator==(const PointSet::iterator& a, const PointSet::iterator& b) {
    return a.tree_ == b.tree_ && a.result_ == b.result_ && a.position_ == b.position_;
}

bool operator!=(const PointSet::iterator& a, const PointSet::iterator& b) {
    return !(a == b);
}
} // namespace kdtree
