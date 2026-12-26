#include "primitives.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <ostream>
#include <queue>

namespace {
using Candidates = std::priority_queue<std::pair<double, Point>>;

void add_candidate(Candidates& candidates, const Point& point, const Point& query,
                   std::size_t k) {
    const double distance = point.distance(query);
    if (candidates.size() < k) {
        candidates.emplace(distance, point);
    } else if (distance < candidates.top().first) {
        candidates.pop();
        candidates.emplace(distance, point);
    }
}
} // namespace

Point::Point(double x, double y) : x_(x), y_(y) {}

double Point::x() const { return x_; }
double Point::y() const { return y_; }

double Point::distance(const Point& other) const {
    return std::hypot(x_ - other.x_, y_ - other.y_);
}

bool Point::operator<(const Point& other) const {
    return x_ < other.x_ || (x_ == other.x_ && y_ < other.y_);
}

bool Point::operator>(const Point& other) const { return other < *this; }
bool Point::operator<=(const Point& other) const { return !(other < *this); }
bool Point::operator>=(const Point& other) const { return !(*this < other); }

bool Point::operator==(const Point& other) const {
    return x_ == other.x_ && y_ == other.y_;
}

bool Point::operator!=(const Point& other) const { return !(*this == other); }

std::ostream& operator<<(std::ostream& out, const Point& point) {
    return out << point.x() << ' ' << point.y();
}

Rect::Rect(const Point& left_bottom, const Point& right_top)
    : left_bottom_(left_bottom), right_top_(right_top) {}

double Rect::xmin() const { return left_bottom_.x(); }
double Rect::ymin() const { return left_bottom_.y(); }
double Rect::xmax() const { return right_top_.x(); }
double Rect::ymax() const { return right_top_.y(); }

double Rect::distance(const Point& point) const {
    const Point closest(std::clamp(point.x(), xmin(), xmax()),
                        std::clamp(point.y(), ymin(), ymax()));
    return closest.distance(point);
}

bool Rect::contains(const Point& point) const {
    return xmin() <= point.x() && point.x() <= xmax()
        && ymin() <= point.y() && point.y() <= ymax();
}

bool Rect::intersects(const Rect& other) const {
    return xmin() <= other.xmax() && other.xmin() <= xmax()
        && ymin() <= other.ymax() && other.ymin() <= ymax();
}

namespace rbtree {
PointSet::PointSet(const std::string& filename) {
    if (filename.empty()) {
        return;
    }
    std::ifstream input(filename);
    double x, y;
    while (input >> x >> y) {
        put(Point(x, y));
    }
}

bool PointSet::empty() const { return points_.empty(); }
std::size_t PointSet::size() const { return points_.size(); }
void PointSet::put(const Point& point) { points_.insert(point); }
bool PointSet::contains(const Point& point) const { return points_.count(point) != 0; }

PointSet::iterator PointSet::begin() const {
    return empty() ? iterator() : iterator(&points_, points_.begin());
}

PointSet::iterator PointSet::end() const {
    return empty() ? iterator() : iterator(&points_, points_.end());
}

std::pair<PointSet::iterator, PointSet::iterator> PointSet::make_range(Storage points) {
    if (points.empty()) {
        return {};
    }
    auto result = std::make_shared<const Storage>(std::move(points));
    return {iterator(result.get(), result->begin(), result),
            iterator(result.get(), result->end(), result)};
}

std::pair<PointSet::iterator, PointSet::iterator> PointSet::range(const Rect& rect) const {
    Storage result;
    for (const Point& point : points_) {
        if (rect.contains(point)) {
            result.insert(result.end(), point);
        }
    }
    return make_range(std::move(result));
}

std::optional<Point> PointSet::nearest(const Point& query) const {
    if (empty()) {
        return std::nullopt;
    }
    auto best = points_.begin();
    double best_distance = best->distance(query);
    for (auto it = std::next(best); it != points_.end(); ++it) {
        const double distance = it->distance(query);
        if (distance < best_distance) {
            best = it;
            best_distance = distance;
        }
    }
    return *best;
}

std::pair<PointSet::iterator, PointSet::iterator> PointSet::nearest(
    const Point& query, std::size_t k) const {
    if (k == 0) {
        return {};
    }
    Candidates candidates;
    for (const Point& point : points_) {
        add_candidate(candidates, point, query, k);
    }
    Storage result;
    while (!candidates.empty()) {
        result.insert(candidates.top().second);
        candidates.pop();
    }
    return make_range(std::move(result));
}

std::ostream& operator<<(std::ostream& out, const PointSet& points) {
    for (const Point& point : points) {
        out << point << '\n';
    }
    return out;
}

PointSet::iterator::iterator(const Storage* source, Storage::const_iterator position,
                             std::shared_ptr<const Storage> owner)
    : source_(source), position_(position), owner_(std::move(owner)) {}

PointSet::iterator::reference PointSet::iterator::operator*() const { return *position_; }
PointSet::iterator::pointer PointSet::iterator::operator->() const { return &**this; }

PointSet::iterator& PointSet::iterator::operator++() {
    ++position_;
    return *this;
}

PointSet::iterator PointSet::iterator::operator++(int) {
    auto previous = *this;
    ++*this;
    return previous;
}

bool operator==(const PointSet::iterator& lhs, const PointSet::iterator& rhs) {
    return lhs.source_ == rhs.source_ && (!lhs.source_ || lhs.position_ == rhs.position_);
}

bool operator!=(const PointSet::iterator& lhs, const PointSet::iterator& rhs) {
    return !(lhs == rhs);
}
} // namespace rbtree

namespace kdtree {
bool PointSet::Node::goes_left(const Point& other) const {
    if (split_x || other.y() == point.y()) {
        return other < point;
    }
    return other.y() < point.y();
}

Rect PointSet::Node::child_bounds(bool left_child) const {
    Point lower(bounds.xmin(), bounds.ymin());
    Point upper(bounds.xmax(), bounds.ymax());
    if (left_child) {
        upper = split_x ? Point(point.x(), upper.y()) : Point(upper.x(), point.y());
    } else {
        lower = split_x ? Point(point.x(), lower.y()) : Point(lower.x(), point.y());
    }
    return Rect(lower, upper);
}

PointSet::PointSet(const std::string& filename) {
    if (filename.empty()) {
        return;
    }
    std::ifstream input(filename);
    double x, y;
    while (input >> x >> y) {
        put(Point(x, y));
    }
}

bool PointSet::empty() const { return nodes_.empty(); }
std::size_t PointSet::size() const { return nodes_.size(); }

std::size_t PointSet::find(const Point& point) const {
    std::size_t index = 0;
    while (nodes_[index].point != point) {
        const Node& node = nodes_[index];
        const std::size_t next = node.goes_left(point) ? node.left : node.right;
        if (next == no_node) {
            break;
        }
        index = next;
    }
    return index;
}

void PointSet::put(const Point& point) {
    if (empty()) {
        const double inf = std::numeric_limits<double>::infinity();
        nodes_.push_back({point, Rect(Point(-inf, -inf), Point(inf, inf)), no_node, true});
        return;
    }

    const std::size_t parent = find(point);
    const Node& node = nodes_[parent];
    if (node.point == point) {
        return;
    }
    const bool left = node.goes_left(point);
    const std::size_t index = size();
    nodes_.push_back({point, node.child_bounds(left), parent, !node.split_x});
    if (left) {
        nodes_[parent].left = index;
    } else {
        nodes_[parent].right = index;
    }
}

bool PointSet::contains(const Point& point) const {
    return !empty() && nodes_[find(point)].point == point;
}

PointSet::iterator PointSet::begin() const {
    return empty() ? iterator() : iterator(this, 0);
}

PointSet::iterator PointSet::end() const {
    return empty() ? iterator() : iterator(this, no_node);
}

std::pair<PointSet::iterator, PointSet::iterator> PointSet::make_range(std::vector<Point> points) {
    if (points.empty()) {
        return {};
    }
    auto result = std::make_shared<const std::vector<Point>>(std::move(points));
    return {iterator(result, 0), iterator(result, result->size())};
}

std::pair<PointSet::iterator, PointSet::iterator> PointSet::range(const Rect& rect) const {
    if (empty()) {
        return {};
    }
    std::vector<Point> result;
    std::vector<std::size_t> pending{0};
    while (!pending.empty()) {
        const Node& node = nodes_[pending.back()];
        pending.pop_back();
        if (!rect.intersects(node.bounds)) {
            continue;
        }
        if (rect.contains(node.point)) {
            result.push_back(node.point);
        }
        if (node.right != no_node) {
            pending.push_back(node.right);
        }
        if (node.left != no_node) {
            pending.push_back(node.left);
        }
    }
    return make_range(std::move(result));
}

std::optional<Point> PointSet::nearest(const Point& query) const {
    auto [first, last] = nearest(query, 1);
    if (first == last) {
        return std::nullopt;
    }
    return *first;
}

std::pair<PointSet::iterator, PointSet::iterator> PointSet::nearest(
    const Point& query, std::size_t k) const {
    if (empty() || k == 0) {
        return {};
    }
    Candidates candidates;
    std::vector<std::size_t> pending{0};
    while (!pending.empty()) {
        const Node& node = nodes_[pending.back()];
        pending.pop_back();
        if (candidates.size() == k && node.bounds.distance(query) > candidates.top().first) {
            continue;
        }
        add_candidate(candidates, node.point, query, k);

        const bool left = node.goes_left(query);
        const std::size_t near = left ? node.left : node.right;
        const std::size_t far = left ? node.right : node.left;
        if (far != no_node) {
            pending.push_back(far);
        }
        if (near != no_node) {
            pending.push_back(near);
        }
    }

    std::vector<Point> result;
    result.reserve(candidates.size());
    while (!candidates.empty()) {
        result.push_back(candidates.top().second);
        candidates.pop();
    }
    return make_range(std::move(result));
}

std::ostream& operator<<(std::ostream& out, const PointSet& points) {
    for (const Point& point : points) {
        out << point << '\n';
    }
    return out;
}

PointSet::iterator::iterator(const PointSet* tree, std::size_t index)
    : tree_(tree), index_(index) {}

PointSet::iterator::iterator(std::shared_ptr<const std::vector<Point>> result, std::size_t index)
    : result_(std::move(result)), index_(index) {}

PointSet::iterator::reference PointSet::iterator::operator*() const {
    return tree_ ? tree_->nodes_[index_].point : (*result_)[index_];
}

PointSet::iterator::pointer PointSet::iterator::operator->() const { return &**this; }

PointSet::iterator& PointSet::iterator::operator++() {
    if (result_) {
        ++index_;
        return *this;
    }

    const auto& nodes = tree_->nodes_;
    const Node& node = nodes[index_];
    if (node.left != no_node) {
        index_ = node.left;
    } else if (node.right != no_node) {
        index_ = node.right;
    } else {
        while (nodes[index_].parent != no_node) {
            const std::size_t parent = nodes[index_].parent;
            if (nodes[parent].left == index_ && nodes[parent].right != no_node) {
                index_ = nodes[parent].right;
                return *this;
            }
            index_ = parent;
        }
        index_ = no_node;
    }
    return *this;
}

PointSet::iterator PointSet::iterator::operator++(int) {
    auto previous = *this;
    ++*this;
    return previous;
}

bool operator==(const PointSet::iterator& lhs, const PointSet::iterator& rhs) {
    return lhs.tree_ == rhs.tree_ && lhs.result_ == rhs.result_ && lhs.index_ == rhs.index_;
}

bool operator!=(const PointSet::iterator& lhs, const PointSet::iterator& rhs) {
    return !(lhs == rhs);
}
} // namespace kdtree
