// Chapter 12: C interface to the libraries of nav2_amcl (ROS 2 Humble), used by test_amcl_localization.py
// to compare the book code with the filter that Nav2 really runs. No node is started here.
//
// The test builds this file by itself in a sourced Humble environment. By hand
// (P = /opt/ros/humble, or $CONDA_PREFIX with RoboStack):
//   ${CXX:-g++} -std=c++17 -shared -fPIC docs/scripts/amcl_nav2.cpp -o /tmp/libamcl.so
//       -I$P/include/nav2_amcl -I$P/include -L$P/lib -Wl,-rpath,$P/lib -Wl,--allow-shlib-undefined
//       -lpf_lib -lmap_lib -lsensors_lib -lmotions_lib
#include <cmath>
#include <cstdlib>
#include <cstring>

extern "C" {  // pf_lib is compiled as C, but these headers do not say so
#include "nav2_amcl/pf/pf_vector.hpp"
#include "nav2_amcl/pf/pf_kdtree.hpp"
}
#include "nav2_amcl/map/map.hpp"
#include "nav2_amcl/motion_model/differential_motion_model.hpp"
#include "nav2_amcl/pf/pf.hpp"
#include "nav2_amcl/sensors/laser/laser.hpp"

namespace {

map_t* make_map(const signed char* occupied, int nx, int ny, double res, double x0, double y0, double d_max) {
  map_t* m = map_alloc();
  m->size_x = nx;
  m->size_y = ny;
  m->scale = res;
  m->origin_x = x0 + (nx / 2) * res;  // same shift as AmclNode::convertMap
  m->origin_y = y0 + (ny / 2) * res;
  m->cells = static_cast<map_cell_t*>(calloc(nx * ny, sizeof(map_cell_t)));
  for (int i = 0; i < nx * ny; ++i) m->cells[i].occ_state = occupied[i] ? 1 : -1;
  map_update_cspace(m, d_max);
  return m;
}

// `random_pose` receives the pose drawn by the recovery step.
pf_vector_t random_pose(void* data) { return *static_cast<pf_vector_t*>(data); }

pf_t* make_filter(const double* poses, const double* w, int n, int n_min, int n_max,
                  double err, double z, double a_slow = 0, double a_fast = 0) {
  pf_t* pf = pf_alloc(n_min, n_max, a_slow, a_fast, random_pose);
  pf->pop_err = err;
  pf->pop_z = z;
  pf_sample_set_t* set = pf->sets + pf->current_set;
  set->sample_count = n;
  pf_kdtree_clear(set->kdtree);
  for (int i = 0; i < n; ++i) {
    memcpy(set->samples[i].pose.v, poses + 3 * i, 3 * sizeof(double));
    set->samples[i].weight = w ? w[i] : 1.0 / n;
    pf_kdtree_insert(set->kdtree, set->samples[i].pose, set->samples[i].weight);
  }
  pf_cluster_stats(pf, set);
  return pf;
}

}  // namespace

extern "C" {

// Distance [m] of every cell to the nearest occupied cell, as stored by nav2_amcl.
void amcl_field(const signed char* occ, int nx, int ny, double res, double d_max, double* out) {
  map_t* m = make_map(occ, nx, ny, res, 0, 0, d_max);
  for (int i = 0; i < nx * ny; ++i) out[i] = m->cells[i].occ_dist;
  map_free(m);
}

// Normalised weights after one sensor update that starts from equal weights. model: 0 = likelihood_field,
// 1 = likelihood_field_prob, 2 = beam. averages: {w_slow, w_fast} after the update.
void amcl_weights(const signed char* occ, int nx, int ny, double res, double x0, double y0, double d_max,
                  const double* poses, int n, const double* mount, const double* ranges, int n_rays,
                  double angle_inc, double range_max, int beams, double z_hit, double z_rand, double sigma,
                  int model, double* out, double* averages) {
  map_t* m = make_map(occ, nx, ny, res, x0, y0, d_max);
  pf_t* pf = make_filter(poses, nullptr, n, 1, n, 0.05, 0.99, 0.001, 0.1);
  nav2_amcl::Laser* laser;
  if (model == 0) laser = new nav2_amcl::LikelihoodFieldModel(z_hit, z_rand, sigma, d_max, beams, m);
  else if (model == 1)
    laser = new nav2_amcl::LikelihoodFieldModelProb(z_hit, z_rand, sigma, d_max, false, 0.5, 0.3, 0.9, beams, m);
  else
    laser = new nav2_amcl::BeamModel(z_hit, 0.05, 0.05, z_rand, sigma, 0.1, 0.0, beams, m);
  pf_vector_t pose{};
  memcpy(pose.v, mount, 3 * sizeof(double));
  laser->SetLaserPose(pose);
  {
    nav2_amcl::LaserData data;
    data.laser = laser;
    data.range_count = n_rays;
    data.range_max = range_max;
    data.ranges = new double[n_rays][2];
    for (int i = 0; i < n_rays; ++i) {
      data.ranges[i][0] = ranges[i];
      data.ranges[i][1] = i * angle_inc;
    }
    laser->sensorUpdate(pf, &data);
  }
  for (int i = 0; i < n; ++i) out[i] = pf->sets[pf->current_set].samples[i].weight;
  averages[0] = pf->w_slow;
  averages[1] = pf->w_fast;
  delete laser;
  pf_free(pf);
  map_free(m);
}

// Move every pose with the differential motion model. pose: odometry after the motion, delta: its change.
void amcl_motion(double* poses, int n, const double* pose, const double* delta, const double* alpha) {
  pf_t* pf = make_filter(poses, nullptr, n, 1, n, 0.05, 0.99);
  nav2_amcl::DifferentialMotionModel model;
  model.initialize(alpha[0], alpha[1], alpha[2], alpha[3], 0.0);
  pf_vector_t p{}, d{};
  memcpy(p.v, pose, 3 * sizeof(double));
  memcpy(d.v, delta, 3 * sizeof(double));
  model.odometryUpdate(pf, p, d);
  for (int i = 0; i < n; ++i) memcpy(poses + 3 * i, pf->sets[pf->current_set].samples[i].pose.v, 3 * sizeof(double));
  pf_free(pf);
}

// One resampling step. averages: {w_slow, w_fast}, updated in place. out must hold n_max poses.
// info: {bins, clusters, random poses drawn}. best: mean pose of the heaviest cluster. Returns the count.
int amcl_resample(const double* poses, const double* w, int n, int n_min, int n_max, double err, double z,
                  double* averages, double* out, int* info, double* best) {
  pf_t* pf = make_filter(poses, w, n, n_min, n_max, err, z, 0.001, 0.1);
  pf->w_slow = averages[0];
  pf->w_fast = averages[1];
  pf_vector_t kidnapped{};
  kidnapped.v[0] = 1e3;  // marks the poses that come from the recovery step
  pf_update_resample(pf, &kidnapped);
  const pf_sample_set_t* set = pf->sets + pf->current_set;
  info[0] = set->kdtree->leaf_count;
  info[1] = set->cluster_count;
  info[2] = 0;
  for (int i = 0; i < set->sample_count; ++i) {
    memcpy(out + 3 * i, set->samples[i].pose.v, 3 * sizeof(double));
    info[2] += set->samples[i].pose.v[0] == 1e3;
  }
  averages[0] = pf->w_slow;
  averages[1] = pf->w_fast;
  double heaviest = 0;
  for (int c = 0; c < set->cluster_count; ++c) {
    double weight;
    pf_vector_t mean;
    pf_matrix_t cov;
    if (pf_get_cluster_stats(pf, c, &weight, &mean, &cov) && weight > heaviest) {
      heaviest = weight;
      memcpy(best, mean.v, 3 * sizeof(double));
    }
  }
  const int count = set->sample_count;
  pf_free(pf);
  return count;
}

// Cell size of the histogram used by KLD-sampling and clustering.
void amcl_bin_size(double* out) {
  pf_t* pf = pf_alloc(1, 1, 0, 0, random_pose);
  memcpy(out, pf->sets[0].kdtree->size, 3 * sizeof(double));
  pf_free(pf);
}
}
