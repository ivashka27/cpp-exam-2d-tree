#include "primitives.h"
#include <stdexcept>
#include <cmath>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <memory>
#include <set>
#include <ostream>
#include <limits>
#include <queue>
#include <tuple>
#include <utility>
namespace {
[[noreturn]] void unimplemented(const char* method) {
    throw std::logic_error(method);
}
} // namespace

Point::Point(double x, double y) {
    x1 = x;
    y1 = y;
}
double Point::x() const {
    return x1;
}
double Point::y() const {
    return y1;
}
double Point::distance(const Point& a) const {
    double r1 = x1 - a.x1;
    double r2 = y1 - a.y1;
    return sqrt(r1 * r1 + r2 * r2);
}
bool Point::operator<(const Point& a) const {
    if (x1 != a.x1) {
        return x1 < a.x1;
    }
    else {
        return y1 < a.y1;
    }
}
bool Point::operator>(const Point& a) const {
    return a < *this;
}
bool Point::operator<=(const Point& a) const {
    return !(*this > a);
}
bool Point::operator>=(const Point& a) const {
    return !(*this < a);
}
bool Point::operator==(const Point& a) const {
    return x1 == a.x1 && y1 == a.y1;
}
bool Point::operator!=(const Point& a) const {
    return !(*this == a);
}
std::ostream& operator<<(std::ostream& b, const Point& a) {
    return b << a.x() << " " << a.y();
}

Rect::Rect(const Point& left_bottom, const Point& right_top) {
    min_x = left_bottom.x();
    min_y = left_bottom.y();
    max_x = right_top.x();
    max_y = right_top.y();
}
double Rect::xmin() const {
    return min_x;
}
double Rect::ymin() const {
    return min_y;
}
double Rect::xmax() const {
    return max_x;
}
double Rect::ymax() const {
    return max_y;
}
double Rect::distance(const Point& a) const {
    double r1 = 0;
    double r2 = 0;
    if (a.x() < min_x) {
        r1 = min_x - a.x();
    }
    else if (a.x() > max_x) {
        r1 = a.x() - max_x;
    }
    if (a.y() < min_y) {
        r2 = min_y - a.y();
    }
    else if (a.y() > max_y) {
        r2 = a.y() - max_y;
    }
    return sqrt(r1*r1 + r2*r2);
}
bool Rect::contains(const Point& a) const {
    return a.x() >= min_x && a.x() <= max_x && a.y() >= min_y && a.y() <= max_y;
}
bool Rect::intersects(const Rect& c) const {
    if (max_x < c.min_x || c.max_x < min_x || c.max_y < min_y || max_y < c.min_y) {
        return false;
    }
    return true;
}

namespace rbtree {
PointSet::PointSet(const std::string& filename) {
    if (filename.empty()){
        return ;
    }
    std::ifstream file(filename);
    double x, y;
    while (file >> x >> y) {
        point.insert(Point(x,y));
    }
}
bool PointSet::empty() const {
    return point.empty();
}
std::size_t PointSet::size() const {
    return point.size();
}
void PointSet::put(const Point& a) {
    point.insert(a);
}
bool PointSet::contains(const Point& a) const {
    return point.find(a) != point.end();
}
PointSet::iterator PointSet::begin() const {
    iterator b_1;
    b_1.b_1 = point.begin();
    b_1.is_view = false;
    return b_1;
}
PointSet::iterator PointSet::end() const {
    iterator b_1;
    b_1.b_1 = point.end();
    b_1.is_view = false;
    return b_1;
}
std::pair<PointSet::iterator, PointSet::iterator> PointSet::range(const Rect& r) const {
    auto r_1 = std::make_shared<std::vector<Point>>();
    for (const Point& a: point) {
        if (r.contains(a)) {
            r_1->push_back(a);
        }
    }
    iterator f;
    iterator l;
    f.a_1 = r_1;
    f.idx = 0;
    f.is_view = true;
    l.a_1 = r_1;
    l.idx = r_1->size();
    l.is_view = true;
    return {f,l};
}
std::optional<Point> PointSet::nearest(const Point& query) const {
    if (point.empty()) {
        return std::nullopt;
    }
    auto r_2 = point.begin();
    double r_2_distance = r_2->distance(query);
    for (auto b_1 = point.begin(); b_1 != point.end(); ++b_1) {
        double cur_distance = b_1->distance(query);
        if (cur_distance < r_2_distance) {
            r_2 = b_1;
            r_2_distance = cur_distance;
        }
    }
    return *r_2;
}
std::pair<PointSet::iterator, PointSet::iterator> PointSet::nearest(const Point& query, std::size_t k) const {
    auto r_1 = std::make_shared<std::vector<Point>>();
    std::vector<std::pair<double, Point>> dists;
    for (const Point& a : point) {
        double cur_distance = a.distance(query);
        dists.push_back({cur_distance, a});
    }
    std::sort(
        dists.begin(),
        dists.end(),
        [](const std::pair<double, Point>& a,
           const std::pair<double, Point>& b) {
            return a.first < b.first;
        }
    );
    for (std::size_t i = 0; i < k && i < dists.size(); ++i) {
        r_1->push_back(dists[i].second);
    }
    iterator f;
    iterator l;
    f.a_1 = r_1;
    f.idx = 0;
    f.is_view = true;
    l.a_1 = r_1;
    l.idx = r_1->size();
    l.is_view = true;
    return {f, l};
}
std::ostream& operator<<(std::ostream& output, const PointSet& set) {
    for (const Point& a : set.point) {
        output << a << '\n';
    }
    return output;
}

PointSet::iterator::reference PointSet::iterator::operator*() const {
    if (is_view) {
        return (*a_1)[idx];
    }
    return *b_1;
}
PointSet::iterator::pointer PointSet::iterator::operator->() const {
    if (is_view) {
        return &(*a_1)[idx];
    }
    return &(*b_1);
}
PointSet::iterator& PointSet::iterator::operator++() {
    if (is_view) {
        ++idx;
    }
    else {
        ++b_1;
    }
    return *this;
}
PointSet::iterator PointSet::iterator::operator++(int) {
    iterator b_1 = *this;
    ++(*this);
    return b_1;
}
bool operator==(const PointSet::iterator& a, const PointSet::iterator& b) {
    if (a.is_view != b.is_view) {
        return false;
    }
    if (a.is_view) {
        return a.a_1 == b.a_1 && a.idx == b.idx;
    }
    return a.b_1 == b.b_1;
}
bool operator!=(const PointSet::iterator& a, const PointSet::iterator& b) {
    return !(a == b);
}
}

namespace kdtree {
PointSet::PointSet(const std::string& filename) {
    if (filename.empty()) {
        return;
    }
    std::ifstream file(filename);
    double x, y;
    while (file >> x >> y) {
        put(Point(x, y));
    }
}
bool PointSet::empty() const {
    return nodes.empty();
}
std::size_t PointSet::size() const {
    return nodes.size();
}
void PointSet::put(const Point& p) {
    if (nodes.empty()) {
        nodes.push_back({p});
        return;
    }
    int current = 0;
    bool by_x = true;
    bool left = false;
    while (true) {
        const Point& v = nodes[current].val;
        if (v == p) {
            return;
        }
        if (by_x) {
            left = p < v;
        } else {
            left = Point(p.y(), p.x()) < Point(v.y(), v.x());
        }
        int next;
        if (left) {
            next = nodes[current].left;
        } else {
            next = nodes[current].right;
        }
        if (next == -1) {
            break;
        }
        current = next;
        by_x = !by_x;
    }
    const int added = static_cast<int>(nodes.size());
    nodes.push_back({p, current});
    if (left) {
        nodes[current].left = added;
    } else {
        nodes[current].right = added;
    }
}
bool PointSet::contains(const Point& p) const {
    int current = -1;
    if (!nodes.empty()) {
        current = 0;
    }
    bool by_x = true;
    while (current != -1) {
        const Node& n = nodes[current];
        if (n.val == p) {
            return true;
        }
        bool left;
        if (by_x) {
            left = p < n.val;
        } else {
            left = Point(p.y(), p.x()) < Point(n.val.y(), n.val.x());
        }
        if (left) {
            current = n.left;
        } else {
            current = n.right;
        }
        by_x = !by_x;
    }
    return false;
}
PointSet::iterator PointSet::begin() const {
    iterator temp;
    temp.tree = &nodes;
    if (!nodes.empty()) {
        temp.node = 0;
    }
    return temp;
}
PointSet::iterator PointSet::end() const {
    iterator temp;
    temp.tree = &nodes;
    return temp;
}
std::pair<PointSet::iterator, PointSet::iterator> PointSet::Result(std::vector<Point> point) {
    auto data = std::make_shared<const std::vector<Point>>(std::move(point));
    iterator f;
    iterator l;
    f.res = data;
    l.res = data;
    l.idx = data->size();
    return {f, l};
}
std::pair<PointSet::iterator, PointSet::iterator> PointSet::range(const Rect& r) const {
    std::vector<Point> found;
    std::vector<std::tuple<int, bool, Rect>> stack;
    const double inf = std::numeric_limits<double>::infinity();
    if (!nodes.empty()) {
        stack.push_back({0, true, Rect(Point(-inf, -inf), Point(inf, inf))});
    }
    while (!stack.empty()) {
        const auto [node, by_x, area] = stack.back();
        stack.pop_back();
        if (!r.intersects(area)) {
            continue;
        }
        const Node& n = nodes[node];
        if (r.contains(n.val)) {
            found.push_back(n.val);
        }
        double left_xmax = area.xmax();
        double left_ymax = area.ymax();
        double right_xmin = area.xmin();
        double right_ymin = area.ymin();
        if (by_x) {
            left_xmax = n.val.x();
            right_xmin = n.val.x();
        } else {
            left_ymax = n.val.y();
            right_ymin = n.val.y();
        }
        const Rect left(Point(area.xmin(), area.ymin()), Point(left_xmax, left_ymax));
        const Rect right(Point(right_xmin, right_ymin), Point(area.xmax(), area.ymax()));
        if (n.left != -1) {
            stack.push_back({n.left, !by_x, left});
        }
        if (n.right != -1) {
            stack.push_back({n.right, !by_x, right});
        }
    }
    return Result(std::move(found));
}
std::vector<Point> PointSet::findNear(const Point& query, std::size_t k) const {
    std::priority_queue<std::pair<double, Point>> best;
    std::vector<std::tuple<int, bool, Rect>> stack;
    const double inf = std::numeric_limits<double>::infinity();
    if (k > 0 && !nodes.empty()) {
        stack.push_back({0, true, Rect(Point(-inf, -inf), Point(inf, inf))});
    }
    while (!stack.empty()) {
        const auto [node, by_x, area] = stack.back();
        stack.pop_back();
        if (best.size() == k && area.distance(query) > best.top().first) {
            continue;
        }
        const Node& n = nodes[node];
        const double distance = n.val.distance(query);
        if (best.size() < k) {
            best.push({distance, n.val});
        } else if (distance < best.top().first) {
            best.pop();
            best.push({distance, n.val});
        }
        double left_xmax = area.xmax();
        double left_ymax = area.ymax();
        double right_xmin = area.xmin();
        double right_ymin = area.ymin();
        if (by_x) {
            left_xmax = n.val.x();
            right_xmin = n.val.x();
        } else {
            left_ymax = n.val.y();
            right_ymin = n.val.y();
        }
        const Rect left(Point(area.xmin(), area.ymin()), Point(left_xmax, left_ymax));
        const Rect right(Point(right_xmin, right_ymin), Point(area.xmax(), area.ymax()));
        bool goLeft;
        if (by_x) {
            goLeft = query < n.val;
        } else {
            goLeft = Point(query.y(), query.x()) < Point(n.val.y(), n.val.x());
        }
        if (goLeft) {
            if (n.right != -1) {
                stack.push_back({n.right, !by_x, right});
            }
            if (n.left != -1) {
                stack.push_back({n.left, !by_x, left});
            }
        } else {
            if (n.left != -1) {
                stack.push_back({n.left, !by_x, left});
            }
            if (n.right != -1) {
                stack.push_back({n.right, !by_x, right});
            }
        }
    }
    std::vector<Point> found;
    while (!best.empty()) {
        found.push_back(best.top().second);
        best.pop();
    }
    return found;
}

std::optional<Point> PointSet::nearest(const Point& query) const {
    const auto found = findNear(query, 1);
    if (found.empty()) {
        return std::nullopt;
    }
    return found.front();
}
std::pair<PointSet::iterator, PointSet::iterator> PointSet::nearest(const Point& query, std::size_t k) const {
    return Result(findNear(query, k));
}
std::ostream& operator<<(std::ostream& output, const PointSet& set) {
    for (const Point& p : set) {
        output << p << '\n';
    }
    return output;
}

PointSet::iterator::reference PointSet::iterator::operator*() const {
    if (res) {
        return (*res)[idx];
    }
    return (*tree)[node].val;
}
PointSet::iterator::pointer PointSet::iterator::operator->() const {
    return &**this;
}
PointSet::iterator& PointSet::iterator::operator++() {
    if (res) {
        ++idx;
        return *this;
    }
    const std::vector<Node>& t = *tree;
    if (t[node].left != -1) {
        node = t[node].left;
    } else if (t[node].right != -1) {
        node = t[node].right;
    } else {
        int ch = node;
        int pa = t[ch].p;
        while (pa != -1 && (t[pa].right == ch || t[pa].right == -1)) {
            ch = pa;
            pa = t[ch].p;
        }
        if (pa == -1) {
            node = -1;
        } else {
            node = t[pa].right;
        }
    }
    return *this;
}
PointSet::iterator PointSet::iterator::operator++(int) {
    iterator temp = *this;
    ++(*this);
    return temp;
}
bool operator==(const PointSet::iterator& a, const PointSet::iterator& b) {
    return a.tree == b.tree && a.node == b.node && a.res == b.res && a.idx == b.idx;
}
bool operator!=(const PointSet::iterator& a, const PointSet::iterator& b) {
    return !(a == b);
}
}
