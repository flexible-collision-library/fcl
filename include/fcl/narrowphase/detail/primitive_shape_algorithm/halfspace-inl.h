/*
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2011-2014, Willow Garage, Inc.
 *  Copyright (c) 2014-2016, Open Source Robotics Foundation
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Open Source Robotics Foundation nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

/** @author Jia Pan */

#ifndef FCL_NARROWPHASE_DETAIL_HALFSPACE_INL_H
#define FCL_NARROWPHASE_DETAIL_HALFSPACE_INL_H

#include "fcl/narrowphase/detail/primitive_shape_algorithm/halfspace.h"

namespace fcl
{

namespace detail
{

//==============================================================================
extern template
bool sphereHalfspaceIntersect(
    const Sphere<double>& s1, const Transform3<double>& tf1,
    const Halfspace<double>& s2, const Transform3<double>& tf2,
    std::vector<ContactPoint<double>>* contacts);

//==============================================================================
extern template
bool ellipsoidHalfspaceIntersect(
    const Ellipsoid<double>& s1, const Transform3<double>& tf1,
    const Halfspace<double>& s2, const Transform3<double>& tf2,
    std::vector<ContactPoint<double>>* contacts);

//==============================================================================
extern template
bool boxHalfspaceIntersect(
    const Box<double>& s1, const Transform3<double>& tf1,
    const Halfspace<double>& s2, const Transform3<double>& tf2);

//==============================================================================
extern template
bool boxHalfspaceIntersect(
    const Box<double>& s1, const Transform3<double>& tf1,
    const Halfspace<double>& s2, const Transform3<double>& tf2,
    std::vector<ContactPoint<double>>* contacts);

//==============================================================================
extern template
bool capsuleHalfspaceIntersect(
    const Capsule<double>& s1, const Transform3<double>& tf1,
    const Halfspace<double>& s2, const Transform3<double>& tf2,
    std::vector<ContactPoint<double>>* contacts);

//==============================================================================
extern template
bool cylinderHalfspaceIntersect(
    const Cylinder<double>& s1, const Transform3<double>& tf1,
    const Halfspace<double>& s2, const Transform3<double>& tf2,
    std::vector<ContactPoint<double>>* contacts);

//==============================================================================
extern template
bool coneHalfspaceIntersect(
    const Cone<double>& s1, const Transform3<double>& tf1,
    const Halfspace<double>& s2, const Transform3<double>& tf2,
    std::vector<ContactPoint<double>>* contacts);

//==============================================================================
extern template
bool convexHalfspaceIntersect(
    const Convex<double>& s1, const Transform3<double>& tf1,
    const Halfspace<double>& s2, const Transform3<double>& tf2,
    Vector3<double>* contact_points, double* penetration_depth, Vector3<double>* normal);

//==============================================================================
extern template bool convexHalfspaceIntersect(
    const Convex<double>& convex_C, const Transform3<double>& X_FC,
    const Halfspace<double>& half_space_H, const Transform3<double>& X_FH,
    std::vector<ContactPoint<double>>* contacts);

//==============================================================================
extern template
bool halfspaceTriangleIntersect(
    const Halfspace<double>& s1, const Transform3<double>& tf1,
    const Vector3<double>& P1, const Vector3<double>& P2, const Vector3<double>& P3, const Transform3<double>& tf2,
    Vector3<double>* contact_points, double* penetration_depth, Vector3<double>* normal);

//==============================================================================
extern template
bool planeHalfspaceIntersect(
    const Plane<double>& s1, const Transform3<double>& tf1,
    const Halfspace<double>& s2, const Transform3<double>& tf2,
    Plane<double>& pl,
    Vector3<double>& p, Vector3<double>& d,
    double& penetration_depth,
    int& ret);

//==============================================================================
extern template
bool halfspacePlaneIntersect(
    const Halfspace<double>& s1, const Transform3<double>& tf1,
    const Plane<double>& s2, const Transform3<double>& tf2,
    Plane<double>& pl, Vector3<double>& p, Vector3<double>& d,
    double& penetration_depth,
    int& ret);

//==============================================================================
extern template
bool halfspaceIntersect(
    const Halfspace<double>& s1, const Transform3<double>& tf1,
    const Halfspace<double>& s2, const Transform3<double>& tf2,
    Vector3<double>& p, Vector3<double>& d,
    Halfspace<double>& s,
    double& penetration_depth,
    int& ret);

//==============================================================================
template <typename S>
S halfspaceIntersectTolerance()
{
  return 0;
}

//==============================================================================
template <typename S>
bool sphereHalfspaceIntersect(const Sphere<S>& s1, const Transform3<S>& tf1,
                              const Halfspace<S>& s2, const Transform3<S>& tf2,
                              std::vector<ContactPoint<S>>* contacts)
{
  const Halfspace<S> new_s2 = transform(s2, tf2);
  const Vector3<S>& center = tf1.translation();
  const S depth = s1.radius - new_s2.signedDistance(center);

  if (depth >= 0)
  {
    if (contacts)
    {
      const Vector3<S> normal = -new_s2.n; // pointing from s1 to s2
      const Vector3<S> point = center - new_s2.n * s1.radius + new_s2.n * (depth * 0.5);
      const S penetration_depth = depth;

      contacts->emplace_back(normal, point, penetration_depth);
    }

    return true;
  }
  else
  {
    return false;
  }
}

//==============================================================================
template <typename S>
bool ellipsoidHalfspaceIntersect(const Ellipsoid<S>& s1, const Transform3<S>& tf1,
                                 const Halfspace<S>& s2, const Transform3<S>& tf2,
                                 std::vector<ContactPoint<S>>* contacts)
{
  // We first compute a single contact in the ellipsoid coordinates, tf1, then
  // will transform it to the world frame. So we use a new halfspace that is
  // expressed in the ellipsoid coordinates.
  const Halfspace<S>& new_s2 = transform(s2, tf1.inverse(Eigen::Isometry) * tf2);

  // Compute distance between the ellipsoid's center and a contact plane, whose
  // normal is equal to the halfspace's normal.
  const Vector3<S> normal2(std::pow(new_s2.n[0], 2), std::pow(new_s2.n[1], 2), std::pow(new_s2.n[2], 2));
  const Vector3<S> radii2(std::pow(s1.radii[0], 2), std::pow(s1.radii[1], 2), std::pow(s1.radii[2], 2));
  const S center_to_contact_plane = std::sqrt(normal2.dot(radii2));

  // Depth is the distance between the contact plane and the halfspace.
  const S depth = center_to_contact_plane + new_s2.d;

  if (depth >= 0)
  {
    if (contacts)
    {
      // Transform the results to the world coordinates.
      const Vector3<S> normal = tf1.linear() * -new_s2.n; // pointing from s1 to s2
      const Vector3<S> support_vector = (1.0/center_to_contact_plane) * Vector3<S>(radii2[0]*new_s2.n[0], radii2[1]*new_s2.n[1], radii2[2]*new_s2.n[2]);
      const Vector3<S> point_in_halfspace_coords = support_vector * (0.5 * depth / new_s2.n.dot(support_vector) - 1.0);
      const Vector3<S> point = tf1 * point_in_halfspace_coords; // roughly speaking, a middle point of the intersecting volume
      const S penetration_depth = depth;

      contacts->emplace_back(normal, point, penetration_depth);
    }

    return true;
  }
  else
  {
    return false;
  }
}

//==============================================================================
template <typename S>
bool boxHalfspaceIntersect(const Box<S>& s1, const Transform3<S>& tf1,
                           const Halfspace<S>& s2, const Transform3<S>& tf2)
{
  Halfspace<S> new_s2 = transform(s2, tf2);

  const Matrix3<S>& R = tf1.linear();
  const Vector3<S>& T = tf1.translation();

  Vector3<S> Q = R.transpose() * new_s2.n;
  Vector3<S> A(Q[0] * s1.side[0], Q[1] * s1.side[1], Q[2] * s1.side[2]);
  Vector3<S> B = A.cwiseAbs();

  S depth = 0.5 * (B[0] + B[1] + B[2]) - new_s2.signedDistance(T);
  return (depth >= 0);
}

//==============================================================================
template <typename S>
bool boxHalfspaceIntersect(const Box<S>& s1, const Transform3<S>& tf1,
                           const Halfspace<S>& s2, const Transform3<S>& tf2,
                           std::vector<ContactPoint<S>>* contacts)
{
  if(!contacts)
  {
    return boxHalfspaceIntersect(s1, tf1, s2, tf2);
  }
  else
  {
    const Halfspace<S> new_s2 = transform(s2, tf2);

    const Matrix3<S>& R = tf1.linear();
    const Vector3<S>& T = tf1.translation();

    Vector3<S> Q = R.transpose() * new_s2.n;
    Vector3<S> A(Q[0] * s1.side[0], Q[1] * s1.side[1], Q[2] * s1.side[2]);
    Vector3<S> B = A.cwiseAbs();

    S depth = 0.5 * (B[0] + B[1] + B[2]) - new_s2.signedDistance(T);
    if(depth < 0) return false;

    Vector3<S> axis[3];
    axis[0] = R.col(0);
    axis[1] = R.col(1);
    axis[2] = R.col(2);

    /// find deepest point
    Vector3<S> p(T);
    int sign = 0;

    if(std::abs(Q[0] - 1) < halfspaceIntersectTolerance<S>() || std::abs(Q[0] + 1) < halfspaceIntersectTolerance<S>())
    {
      sign = (A[0] > 0) ? -1 : 1;
      p += axis[0] * (0.5 * s1.side[0] * sign);
    }
    else if(std::abs(Q[1] - 1) < halfspaceIntersectTolerance<S>() || std::abs(Q[1] + 1) < halfspaceIntersectTolerance<S>())
    {
      sign = (A[1] > 0) ? -1 : 1;
      p += axis[1] * (0.5 * s1.side[1] * sign);
    }
    else if(std::abs(Q[2] - 1) < halfspaceIntersectTolerance<S>() || std::abs(Q[2] + 1) < halfspaceIntersectTolerance<S>())
    {
      sign = (A[2] > 0) ? -1 : 1;
      p += axis[2] * (0.5 * s1.side[2] * sign);
    }
    else
    {
      for(std::size_t i = 0; i < 3; ++i)
      {
        sign = (A[i] > 0) ? -1 : 1;
        p += axis[i] * (0.5 * s1.side[i] * sign);
      }
    }

    /// compute the contact point from the deepest point
    if (contacts)
    {
      const Vector3<S> normal = -new_s2.n;
      const Vector3<S> point = p + new_s2.n * (depth * 0.5);
      const S penetration_depth = depth;

      contacts->emplace_back(normal, point, penetration_depth);
    }

    return true;
  }
}

//==============================================================================
template <typename S>
bool capsuleHalfspaceIntersect(const Capsule<S>& s1, const Transform3<S>& tf1,
                               const Halfspace<S>& s2, const Transform3<S>& tf2,
                               std::vector<ContactPoint<S>>* contacts)
{
  Halfspace<S> new_s2 = transform(s2, tf2);

  const Matrix3<S>& R = tf1.linear();
  const Vector3<S>& T = tf1.translation();

  Vector3<S> dir_z = R.col(2);

  S cosa = dir_z.dot(new_s2.n);
  if(std::abs(cosa) < halfspaceIntersectTolerance<S>())
  {
    S signed_dist = new_s2.signedDistance(T);
    S depth = s1.radius - signed_dist;
    if(depth < 0) return false;

    if (contacts)
    {
      const Vector3<S> normal = -new_s2.n;
      const Vector3<S> point = T + new_s2.n * (0.5 * depth - s1.radius);
      const S penetration_depth = depth;

      contacts->emplace_back(normal, point, penetration_depth);
    }

    return true;
  }
  else
  {
    int sign = (cosa > 0) ? -1 : 1;
    Vector3<S> p = T + dir_z * (s1.lz * 0.5 * sign);

    S signed_dist = new_s2.signedDistance(p);
    S depth = s1.radius - signed_dist;
    if(depth < 0) return false;

    if (contacts)
    {
      const Vector3<S> normal = -new_s2.n;
      const Vector3<S> point = p - new_s2.n * s1.radius + new_s2.n * (0.5 * depth);  // deepest point
      const S penetration_depth = depth;

      contacts->emplace_back(normal, point, penetration_depth);
    }

    return true;
  }
}

//==============================================================================
template <typename S>
bool cylinderHalfspaceIntersect(const Cylinder<S>& s1, const Transform3<S>& tf1,
                                const Halfspace<S>& s2, const Transform3<S>& tf2,
                                std::vector<ContactPoint<S>>* contacts)
{
  Halfspace<S> new_s2 = transform(s2, tf2);

  const Matrix3<S>& R = tf1.linear();
  const Vector3<S>& T = tf1.translation();

  Vector3<S> dir_z = R.col(2);
  S cosa = dir_z.dot(new_s2.n);

  if(std::abs(cosa) < halfspaceIntersectTolerance<S>())
  {
    S signed_dist = new_s2.signedDistance(T);
    S depth = s1.radius - signed_dist;
    if(depth < 0) return false;

    if (contacts)
    {
      const Vector3<S> normal = -new_s2.n;
      const Vector3<S> point = T + new_s2.n * (0.5 * depth - s1.radius);
      const S penetration_depth = depth;

      contacts->emplace_back(normal, point, penetration_depth);
    }

    return true;
  }
  else
  {
    Vector3<S> C = dir_z * cosa - new_s2.n;
    if(std::abs(cosa + 1) < halfspaceIntersectTolerance<S>() || std::abs(cosa - 1) < halfspaceIntersectTolerance<S>())
      C = Vector3<S>(0, 0, 0);
    else
    {
      S s = C.norm();
      s = s1.radius / s;
      C *= s;
    }

    int sign = (cosa > 0) ? -1 : 1;
    // deepest point
    Vector3<S> p = T + dir_z * (s1.lz * 0.5 * sign) + C;
    S depth = -new_s2.signedDistance(p);
    if(depth < 0) return false;
    else
    {
      if (contacts)
      {
        const Vector3<S> normal = -new_s2.n;
        const Vector3<S> point = p + new_s2.n * (0.5 * depth);
        const S penetration_depth = depth;

        contacts->emplace_back(normal, point, penetration_depth);
      }

      return true;
    }
  }
}

//==============================================================================
template <typename S>
bool coneHalfspaceIntersect(const Cone<S>& s1, const Transform3<S>& tf1,
                            const Halfspace<S>& s2, const Transform3<S>& tf2,
                            std::vector<ContactPoint<S>>* contacts)
{
  Halfspace<S> new_s2 = transform(s2, tf2);

  const Matrix3<S>& R = tf1.linear();
  const Vector3<S>& T = tf1.translation();

  Vector3<S> dir_z = R.col(2);
  S cosa = dir_z.dot(new_s2.n);

  if(cosa < halfspaceIntersectTolerance<S>())
  {
    S signed_dist = new_s2.signedDistance(T);
    S depth = s1.radius - signed_dist;
    if(depth < 0) return false;
    else
    {
      if (contacts)
      {
        const Vector3<S> normal = -new_s2.n;
        const Vector3<S> point = T - dir_z * (s1.lz * 0.5) + new_s2.n * (0.5 * depth - s1.radius);
        const S penetration_depth = depth;

        contacts->emplace_back(normal, point, penetration_depth);
      }

      return true;
    }
  }
  else
  {
    Vector3<S> C = dir_z * cosa - new_s2.n;
    if(std::abs(cosa + 1) < halfspaceIntersectTolerance<S>() || std::abs(cosa - 1) < halfspaceIntersectTolerance<S>())
      C = Vector3<S>(0, 0, 0);
    else
    {
      S s = C.norm();
      s = s1.radius / s;
      C *= s;
    }

    Vector3<S> p1 = T + dir_z * (0.5 * s1.lz);
    Vector3<S> p2 = T - dir_z * (0.5 * s1.lz) + C;

    S d1 = new_s2.signedDistance(p1);
    S d2 = new_s2.signedDistance(p2);

    if(d1 > 0 && d2 > 0) return false;
    else
    {
      if (contacts)
      {
        const S penetration_depth = -std::min(d1, d2);
        const Vector3<S> normal = -new_s2.n;
        const Vector3<S> point = ((d1 < d2) ? p1 : p2) + new_s2.n * (0.5 * penetration_depth);

        contacts->emplace_back(normal, point, penetration_depth);
      }

      return true;
    }
  }
}

//==============================================================================
// TODO(SeanCurtis-TRI): This is generally unused in FCL. Consider killing it.
template <typename S>
bool convexHalfspaceIntersect(const Convex<S>& s1, const Transform3<S>& tf1,
                              const Halfspace<S>& s2, const Transform3<S>& tf2,
                              Vector3<S>* contact_points, S* penetration_depth, Vector3<S>* normal)
{
  Halfspace<S> new_s2 = transform(s2, tf2);

  S depth = std::numeric_limits<S>::max();
  Vector3<S> v = Vector3<S>::Constant(std::numeric_limits<S>::infinity());

  // Note: There are two issues with this for loop:
  //  1. We are transforming *every* vertex in the convex. That's a waste.
  //  2. If we don't report contact results, and we detect collision with the
  //     first vertex, we still process all vertices. Also a waste.
  for (const auto& vertex : s1.getVertices())
  {
    Vector3<S> p = tf1 * vertex;

    S d = new_s2.signedDistance(p);
    if(d < depth)
    {
      depth = d;
      v = p;
    }
  }

  if(depth <= 0)
  {
    // Note: this value for contact_point only works because depth is really
    // signed distance, so negating the normal cancels the negation of the
    // "penetration depth".
    if(contact_points) *contact_points = v - new_s2.n * (0.5 * depth);
    // TODO(SeanCurtis-TRI): This appears to have the wrong sign for depth.
    //  We've actually computed *signed distance* which is -depth.
    if(penetration_depth) *penetration_depth = depth;
    // Note: This points *into* the half space. It is not clear this matches
    // any documented convention.
    if(normal) *normal = -new_s2.n;
    return true;
  }
  else
    return false;
}

//==============================================================================
template <typename S>
bool convexHalfspaceIntersect(const Convex<S>& convex_C,
                              const Transform3<S>& X_FC,
                              const Halfspace<S>& half_space_H,
                              const Transform3<S>& X_FH,
                              std::vector<ContactPoint<S>>* contacts) {
  Halfspace<S> half_space_C = transform(half_space_H, X_FC.inverse() * X_FH);

  Vector3<S> p_CV_deepest =
      Vector3<S>::Constant(std::numeric_limits<S>::infinity());
  S min_signed_distance = std::numeric_limits<S>::max();

  // TODO: Once we have an efficient "support vector" implementation for Convex
  //  (necessary to make GJK run faster with convex), this could benefit by
  //  simply asking for the support vector in the negative normal direction.
  //  That would also make computing normal_C cheaper; it could just be the
  //  product: X_FC.linear().transpose() * X_FH.linear() * half_space_H.n.
  for (const auto& p_CV : convex_C.getVertices()) {
    const S signed_distance = half_space_C.signedDistance(p_CV);
    if (signed_distance < min_signed_distance) {
      min_signed_distance = signed_distance;
      p_CV_deepest = p_CV;
      if (signed_distance <= 0 && contacts == nullptr) return true;
    }
  }

  const bool intersecting = min_signed_distance <= 0;

  if (intersecting && contacts) {
    const Vector3<S> normal_F = X_FH.linear() * half_space_H.n;
    const Vector3<S> p_FV = X_FC * p_CV_deepest;
    // NOTE: penetration depth is defined as the negative of signed distance.
    // So, the depth reported here will always be non-negative.
    const S depth = -min_signed_distance;
    contacts->emplace_back(-normal_F, p_FV + normal_F * (0.5 * depth), depth);
  }

  return intersecting;
}

//==============================================================================
template <typename S>
bool halfspaceTriangleIntersect(const Halfspace<S>& s1, const Transform3<S>& tf1,
                                const Vector3<S>& P1, const Vector3<S>& P2, const Vector3<S>& P3, const Transform3<S>& tf2,
                                Vector3<S>* contact_points, S* penetration_depth, Vector3<S>* normal)
{
  Halfspace<S> new_s1 = transform(s1, tf1);

  Vector3<S> v = tf2 * P1;
  S depth = new_s1.signedDistance(v);

  Vector3<S> p = tf2 * P2;
  S d = new_s1.signedDistance(p);
  if(d < depth)
  {
    depth = d;
    v = p;
  }

  p = tf2 * P3;
  d = new_s1.signedDistance(p);
  if(d < depth)
  {
    depth = d;
    v = p;
  }

  if(depth <= 0)
  {
    if(penetration_depth) *penetration_depth = -depth;
    if(normal) *normal = new_s1.n;
    if(contact_points) *contact_points = v - new_s1.n * (0.5 * depth);
    return true;
  }
  else
    return false;
}

//==============================================================================
template <typename S>
bool planeHalfspaceIntersect(const Plane<S>& s1, const Transform3<S>& tf1,
                             const Halfspace<S>& s2, const Transform3<S>& tf2,
                             Plane<S>& pl,
                             Vector3<S>& p, Vector3<S>& d,
                             S& penetration_depth,
                             int& ret)
{
  Plane<S> new_s1 = transform(s1, tf1);
  Halfspace<S> new_s2 = transform(s2, tf2);

  ret = 0;

  Vector3<S> dir = (new_s1.n).cross(new_s2.n);
  S dir_norm = dir.squaredNorm();
  if(dir_norm < std::numeric_limits<S>::epsilon()) // parallel
  {
    if((new_s1.n).dot(new_s2.n) > 0)
    {
      if(new_s1.d < new_s2.d)
      {
        penetration_depth = new_s2.d - new_s1.d;
        ret = 1;
        pl = new_s1;
        return true;
      }
      else
        return false;
    }
    else
    {
      if(new_s1.d + new_s2.d > 0)
        return false;
      else
      {
        penetration_depth = -(new_s1.d + new_s2.d);
        ret = 2;
        pl = new_s1;
        return true;
      }
    }
  }

  Vector3<S> n = new_s2.n * new_s1.d - new_s1.n * new_s2.d;
  Vector3<S> origin = n.cross(dir);
  origin *= (1.0 / dir_norm);

  p = origin;
  d = dir;
  ret = 3;
  penetration_depth = std::numeric_limits<S>::max();

  return true;
}

//==============================================================================
template <typename S>
bool halfspacePlaneIntersect(const Halfspace<S>& s1, const Transform3<S>& tf1,
                             const Plane<S>& s2, const Transform3<S>& tf2,
                             Plane<S>& pl, Vector3<S>& p, Vector3<S>& d,
                             S& penetration_depth,
                             int& ret)
{
  return planeHalfspaceIntersect(s2, tf2, s1, tf1, pl, p, d, penetration_depth, ret);
}

//==============================================================================
template <typename S>
bool halfspaceIntersect(const Halfspace<S>& s1, const Transform3<S>& tf1,
                        const Halfspace<S>& s2, const Transform3<S>& tf2,
                        Vector3<S>& p, Vector3<S>& d,
                        Halfspace<S>& s,
                        S& penetration_depth,
                        int& ret)
{
  Halfspace<S> new_s1 = transform(s1, tf1);
  Halfspace<S> new_s2 = transform(s2, tf2);

  ret = 0;

  Vector3<S> dir = (new_s1.n).cross(new_s2.n);
  S dir_norm = dir.squaredNorm();
  if(dir_norm < std::numeric_limits<S>::epsilon()) // parallel
  {
    if((new_s1.n).dot(new_s2.n) > 0)
    {
      if(new_s1.d < new_s2.d) // s1 is inside s2
      {
        ret = 1;
        penetration_depth = std::numeric_limits<S>::max();
        s = new_s1;
      }
      else // s2 is inside s1
      {
        ret = 2;
        penetration_depth = std::numeric_limits<S>::max();
        s = new_s2;
      }
      return true;
    }
    else
    {
      if(new_s1.d + new_s2.d > 0) // not collision
        return false;
      else // in each other
      {
        ret = 3;
        penetration_depth = -(new_s1.d + new_s2.d);
        return true;
      }
    }
  }

  Vector3<S> n = new_s2.n * new_s1.d - new_s1.n * new_s2.d;
  Vector3<S> origin = n.cross(dir);
  origin *= (1.0 / dir_norm);

  p = origin;
  d = dir;
  ret = 4;
  penetration_depth = std::numeric_limits<S>::max();

  return true;
}

//==============================================================================
template <typename S>
Vector3<S> halfspaceSupportPoint(const Box<S>& box, const Transform3<S>& tf,
                                 const Vector3<S>& direction) {
  const Vector3<S> local_direction = tf.linear().transpose() * direction;
  Vector3<S> local_point = Vector3<S>::Zero();
  for (int i = 0; i < 3; ++i) {
    if (local_direction[i] > 0)
      local_point[i] = 0.5 * box.side[i];
    else if (local_direction[i] < 0)
      local_point[i] = -0.5 * box.side[i];
  }
  return tf * local_point;
}

//==============================================================================
template <typename S>
Vector3<S> halfspaceSupportPoint(const Sphere<S>& sphere,
                                 const Transform3<S>& tf,
                                 const Vector3<S>& direction) {
  return tf.translation() + sphere.radius * direction.normalized();
}

//==============================================================================
template <typename S>
Vector3<S> halfspaceSupportPoint(const Ellipsoid<S>& ellipsoid,
                                 const Transform3<S>& tf,
                                 const Vector3<S>& direction) {
  const Vector3<S> local_direction = tf.linear().transpose() * direction;
  const Vector3<S> scaled = ellipsoid.radii.cwiseProduct(local_direction);
  const S norm = scaled.norm();
  if (norm <= 0) return tf.translation();
  return tf * (ellipsoid.radii.cwiseProduct(scaled) / norm);
}

//==============================================================================
template <typename S>
Vector3<S> halfspaceSupportPoint(const Capsule<S>& capsule,
                                 const Transform3<S>& tf,
                                 const Vector3<S>& direction) {
  const Vector3<S> local_direction = tf.linear().transpose() * direction;
  const S norm = local_direction.norm();
  Vector3<S> local_point = Vector3<S>::Zero();
  if (norm > 0) local_point = local_direction * (capsule.radius / norm);
  if (local_direction[2] > 0)
    local_point[2] += 0.5 * capsule.lz;
  else if (local_direction[2] < 0)
    local_point[2] -= 0.5 * capsule.lz;
  return tf * local_point;
}

//==============================================================================
template <typename S>
Vector3<S> halfspaceSupportPoint(const Cylinder<S>& cylinder,
                                 const Transform3<S>& tf,
                                 const Vector3<S>& direction) {
  const Vector3<S> local_direction = tf.linear().transpose() * direction;
  const S radial_norm = std::sqrt(local_direction[0] * local_direction[0] +
                                  local_direction[1] * local_direction[1]);
  Vector3<S> local_point = Vector3<S>::Zero();
  if (radial_norm > 0) {
    local_point[0] = cylinder.radius * local_direction[0] / radial_norm;
    local_point[1] = cylinder.radius * local_direction[1] / radial_norm;
  }
  if (local_direction[2] > 0)
    local_point[2] = 0.5 * cylinder.lz;
  else if (local_direction[2] < 0)
    local_point[2] = -0.5 * cylinder.lz;
  return tf * local_point;
}

//==============================================================================
template <typename S>
Vector3<S> halfspaceSupportPoint(const Cone<S>& cone, const Transform3<S>& tf,
                                 const Vector3<S>& direction) {
  const Vector3<S> local_direction = tf.linear().transpose() * direction;
  const S half_length = 0.5 * cone.lz;
  const S radial_norm = std::sqrt(local_direction[0] * local_direction[0] +
                                  local_direction[1] * local_direction[1]);
  const S apex_value = local_direction[2] * half_length;
  const S base_value =
      -local_direction[2] * half_length + cone.radius * radial_norm;
  Vector3<S> local_point = Vector3<S>::Zero();
  if (apex_value >= base_value) {
    local_point[2] = half_length;
  } else {
    local_point[2] = -half_length;
    if (radial_norm > 0) {
      local_point[0] = cone.radius * local_direction[0] / radial_norm;
      local_point[1] = cone.radius * local_direction[1] / radial_norm;
    }
  }
  return tf * local_point;
}

//==============================================================================
template <typename S>
Vector3<S> halfspaceSupportPoint(const Convex<S>& convex,
                                 const Transform3<S>& tf,
                                 const Vector3<S>& direction) {
  const Vector3<S> local_direction = tf.linear().transpose() * direction;
  const auto& vertices = convex.getVertices();
  if (vertices.empty()) return tf.translation();
  auto best = vertices.begin();
  S best_dot = local_direction.dot(*best);
  for (auto it = vertices.begin() + 1; it != vertices.end(); ++it) {
    const S dot = local_direction.dot(*it);
    if (dot > best_dot) {
      best_dot = dot;
      best = it;
    }
  }
  return tf * (*best);
}

//==============================================================================
template <typename S, typename Shape>
bool shapeHalfspaceSignedDistance(const Shape& shape,
                                  const Transform3<S>& shape_tf,
                                  const Halfspace<S>& halfspace,
                                  const Transform3<S>& halfspace_tf,
                                  S* signed_distance, Vector3<S>* shape_point,
                                  Vector3<S>* halfspace_point) {
  const Halfspace<S> world_halfspace = transform(halfspace, halfspace_tf);
  const Vector3<S> direction = -world_halfspace.n;
  const Vector3<S> p_shape = halfspaceSupportPoint(shape, shape_tf, direction);
  const S distance = world_halfspace.signedDistance(p_shape);
  if (signed_distance) *signed_distance = distance;
  if (shape_point) *shape_point = p_shape;
  if (halfspace_point)
    *halfspace_point = p_shape - distance * world_halfspace.n;
  return distance > 0;
}

//==============================================================================
template <typename S>
bool shapeHalfspaceSignedDistance(const Plane<S>& plane,
                                  const Transform3<S>& plane_tf,
                                  const Halfspace<S>& halfspace,
                                  const Transform3<S>& halfspace_tf,
                                  S* signed_distance, Vector3<S>* plane_point,
                                  Vector3<S>* halfspace_point) {
  const Plane<S> world_plane = transform(plane, plane_tf);
  const Halfspace<S> world_halfspace = transform(halfspace, halfspace_tf);
  const Vector3<S> p_plane = world_plane.d * world_plane.n;
  const bool parallel =
      (world_plane.n.cross(world_halfspace.n)).squaredNorm() <=
      std::numeric_limits<S>::epsilon();
  const S distance =
      parallel ? world_plane.n.dot(world_halfspace.n) * world_plane.d -
                     world_halfspace.d
               : -std::numeric_limits<S>::max();
  if (signed_distance) *signed_distance = distance;
  if (plane_point) *plane_point = p_plane;
  if (halfspace_point)
    *halfspace_point =
        parallel ? p_plane - distance * world_halfspace.n : p_plane;
  return distance > 0;
}

//==============================================================================
template <typename S>
bool shapeHalfspaceSignedDistance(const Halfspace<S>& halfspace1,
                                  const Transform3<S>& halfspace1_tf,
                                  const Halfspace<S>& halfspace2,
                                  const Transform3<S>& halfspace2_tf,
                                  S* signed_distance,
                                  Vector3<S>* halfspace1_point,
                                  Vector3<S>* halfspace2_point) {
  const Halfspace<S> world1 = transform(halfspace1, halfspace1_tf);
  const Halfspace<S> world2 = transform(halfspace2, halfspace2_tf);
  const bool parallel = (world1.n.cross(world2.n)).squaredNorm() <=
                        std::numeric_limits<S>::epsilon();
  const S dot = world1.n.dot(world2.n);
  Vector3<S> p1 = world1.d * world1.n;
  Vector3<S> p2 = p1;
  S distance;
  if (parallel && dot < 0) {
    distance = -(world1.d + world2.d);
    p2 = -world2.d * world1.n;
  } else {
    distance = -std::numeric_limits<S>::max();
  }
  if (signed_distance) *signed_distance = distance;
  if (halfspace1_point) *halfspace1_point = p1;
  if (halfspace2_point) *halfspace2_point = p2;
  return distance > 0;
}

//==============================================================================
template <typename S>
bool halfspaceTriangleDistance(const Halfspace<S>& halfspace,
                               const Transform3<S>& halfspace_tf,
                               const Vector3<S>& P1, const Vector3<S>& P2,
                               const Vector3<S>& P3, S* distance,
                               Vector3<S>* halfspace_point,
                               Vector3<S>* triangle_point) {
  const Halfspace<S> world_halfspace = transform(halfspace, halfspace_tf);
  const Vector3<S> vertices[3] = {P1, P2, P3};
  int nearest = 0;
  S signed_distance = world_halfspace.signedDistance(vertices[0]);
  for (int i = 1; i < 3; ++i) {
    const S d = world_halfspace.signedDistance(vertices[i]);
    if (d < signed_distance) {
      signed_distance = d;
      nearest = i;
    }
  }
  if (signed_distance <= 0) {
    if (distance) *distance = -1;
    return false;
  }
  if (distance) *distance = signed_distance;
  if (triangle_point) *triangle_point = vertices[nearest];
  if (halfspace_point)
    *halfspace_point = vertices[nearest] - signed_distance * world_halfspace.n;
  return true;
}

} // namespace detail
} // namespace fcl

#endif
