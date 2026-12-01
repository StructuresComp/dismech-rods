#include "damping_force.h"
#include "rod_mechanics/elastic_joint.h"
#include "rod_mechanics/elastic_rod.h"
#include "rod_mechanics/soft_robots.h"
#include "time_steppers/base_time_stepper.h"

DampingForce::DampingForce(const std::shared_ptr<SoftRobots>& soft_robots, double viscosity)
    : BaseForce(soft_robots), viscosity(viscosity) {
}

DampingForce::~DampingForce() = default;

void DampingForce::computeForce(double dt) {
    auto stepper = weak_stepper.lock();
    int limb_idx = 0;
    for (const auto& limb : soft_robots->limbs) {
        for (int i = 0; i < limb->nv; i++) {
            if (limb->isNodeJoint[i])
                continue;
            Vec3 force = -viscosity * (limb->getVertex(i) - limb->getPreVertex(i)) / dt *
                         limb->voronoi_len(i);
            for (int k = 0; k < 3; k++) {
                int ind = 4 * i + k;
                stepper->addForce(ind, -force[k], limb_idx);  // subtracting external force
            }
        }
        limb_idx++;
    }

    for (const auto& joint : soft_robots->joints) {
        // Each incident edge contributes half its reference length to the joint.
        const double voronoi_len = 0.5 * joint->ref_len.sum();
        Vec3 force = -viscosity * (joint->x - joint->x0) / dt * voronoi_len;
        for (int k = 0; k < 3; k++) {
            int ind = 4 * joint->joint_node + k;
            stepper->addForce(ind, -force[k], joint->joint_limb);
        }
    }
}

void DampingForce::computeForceAndJacobian(double dt) {
    computeForce(dt);

    auto stepper = weak_stepper.lock();
    int limb_idx = 0;
    for (const auto& limb : soft_robots->limbs) {
        // Here, we take advantage of the fact that the damping force Jacobian
        // is a diagonal matrix of identical values.
        for (int i = 0; i < limb->nv; i++) {
            if (limb->isNodeJoint[i])
                continue;
            double jac = -viscosity * limb->voronoi_len(i) / dt;
            for (int k = 0; k < 3; k++) {
                int ind = 4 * i + k;
                stepper->addJacobian(ind, ind, -jac, limb_idx);
            }
        }
        limb_idx++;
    }

    for (const auto& joint : soft_robots->joints) {
        const double voronoi_len = 0.5 * joint->ref_len.sum();
        double jac = -viscosity * voronoi_len / dt;
        for (int k = 0; k < 3; k++) {
            int ind = 4 * joint->joint_node + k;
            stepper->addJacobian(ind, ind, -jac, joint->joint_limb);
        }
    }
}
