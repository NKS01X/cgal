#include <CGAL/Simple_cartesian.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/AABB_traits_2.h>
#include <CGAL/AABB_segment_primitive_2.h>
#include <CGAL/AABB_trees/intersection.h>
#include <CGAL/Intersections_2/Segment_2_Segment_2.h>
#include <iostream>
#include <iterator>
#include <utility>
#include <vector>

using K = CGAL::Simple_cartesian<double>;
using Segment = K::Segment_2;
using Segments = std::vector<Segment>;
using It = Segments::const_iterator;
using Primitive = CGAL::AABB_segment_primitive_2<K, It>;
using Tree = CGAL::AABB_tree<CGAL::AABB_traits_2<K, Primitive>>;

int main() {
  Segments a, b;
  for (double x : {0., 0.25, 0.5, 0.75})
    a.emplace_back(K::Point_2(x, 0), K::Point_2(2, 2));
  for (double x : {3.75, 3.875})
    b.emplace_back(K::Point_2(x, 1.5), K::Point_2(x, 2));

  const K::Aff_transformation_2 shear(1, 1, 0, 0, 1, 0); // (x, y) -> (x+y, y)
  Segments moved;
  int direct_hits = 0;
  for (const auto& s : a) {
    moved.push_back(s.transform(shear));
    for (const auto& t : b)
      if (CGAL::do_intersect(moved.back(), t)) ++direct_hits;
  }

  Tree original(a.cbegin(), a.cend()), target(b.cbegin(), b.cend());
  Tree transformed(moved.cbegin(), moved.cend());
  auto count_pairs = [&](const Tree& first, const auto& options) {
    std::vector<std::pair<It, It>> hits;
    CGAL::AABB_trees::all_pairs_of_intersecting_primitives(
        first, target, std::back_inserter(hits), options);
    return hits.size();
  };

  std::cout << "Direct segment pairs: " << direct_hits << '\n'
            << "Tree built after shear: "
            << count_pairs(transformed, CGAL::parameters::default_values()) << '\n'
            << "Tree queried with shear: "
            << count_pairs(original, CGAL::parameters::transformation(shear)) << '\n';
}
