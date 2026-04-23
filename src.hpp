#ifndef PPCA_SRC_HPP
#define PPCA_SRC_HPP
#include "math.h"

class Controller {

public:
    Controller(const Vec &_pos_tar, double _v_max, double _r, int _id, Monitor *_monitor) {
        pos_tar = _pos_tar;
        v_max = _v_max;
        r = _r;
        id = _id;
        monitor = _monitor;
    }

    void set_pos_cur(const Vec &_pos_cur) {
        pos_cur = _pos_cur;
    }

    void set_v_cur(const Vec &_v_cur) {
        v_cur = _v_cur;
    }

private:
    int id;
    Vec pos_tar;
    Vec pos_cur;
    Vec v_cur;
    double v_max, r;
    Monitor *monitor;

    /////////////////////////////////
    /// TODO: You can add any [private] member variable or [private] member function you need.
    /////////////////////////////////
    
    // Helper function to check if a velocity would cause collision
    bool would_collide(const Vec& v_next) const {
        Vec next_pos = pos_cur + v_next * TIME_INTERVAL;
        
        for (int i = 0; i < monitor->get_robot_number(); ++i) {
            if (i == id) continue;
            
            Vec other_pos = monitor->get_pos_cur(i);
            Vec other_v = monitor->get_v_cur(i);
            Vec other_next_pos = other_pos + other_v * TIME_INTERVAL;
            
            double dist = (next_pos - other_next_pos).norm();
            double min_dist = r + monitor->get_r(i);
            
            if (dist < min_dist) {
                return true;
            }
        }
        return false;
    }
    
    // Helper function to predict collision risk with another robot
    double get_collision_risk(int other_id) const {
        Vec other_pos = monitor->get_pos_cur(other_id);
        Vec other_v = monitor->get_v_cur(other_id);
        double other_r = monitor->get_r(other_id);
        
        // Current distance
        double current_dist = (pos_cur - other_pos).norm();
        double min_dist = r + other_r;
        
        // If already too close, high risk
        if (current_dist < min_dist * 1.5) {
            return 1.0;
        }
        
        // Check if moving towards each other
        Vec relative_pos = other_pos - pos_cur;
        Vec relative_v = other_v - v_cur;
        
        // If getting closer
        if (relative_pos.dot(relative_v) < 0) {
            // Time to closest approach
            double t = -relative_pos.dot(relative_v) / relative_v.norm_sqr();
            if (t > 0 && t < TIME_INTERVAL * 5) { // Look ahead 5 time steps
                Vec future_pos1 = pos_cur + v_cur * t;
                Vec future_pos2 = other_pos + other_v * t;
                double future_dist = (future_pos1 - future_pos2).norm();
                
                if (future_dist < min_dist * 2) {
                    return 1.0 - (future_dist - min_dist) / min_dist;
                }
            }
        }
        
        return 0.0;
    }
    
    // Helper function to find safe velocity towards target
    Vec find_safe_velocity(const Vec& desired_v) const {
        // For simple cases (1-2 robots), use direct approach
        int n_robots = monitor->get_robot_number();
        
        if (n_robots <= 2) {
            // Simple coordination: one robot goes, other waits
            for (int i = 0; i < n_robots; ++i) {
                if (i == id) continue;
                
                Vec other_pos = monitor->get_pos_cur(i);
                double current_dist = (pos_cur - other_pos).norm();
                double min_dist = r + monitor->get_r(i);
                
                // Simple coordination: if we're higher ID and close, let lower ID go first
                if (id > i && current_dist < min_dist * 3.0) {
                    // Check if we're moving towards each other
                    Vec to_other = other_pos - pos_cur;
                    Vec my_direction = (pos_tar - pos_cur).normalize();
                    if (my_direction.dot(to_other) < 0) {
                        return Vec(); // Let lower ID robot pass
                    }
                }
                
                // If too close, move perpendicular
                if (current_dist < min_dist * 2.5) {
                    Vec away_dir = (pos_cur - other_pos).normalize();
                    Vec avoid_v = away_dir * v_max * 0.3;
                    
                    if (!would_collide(avoid_v)) {
                        return avoid_v;
                    }
                    
                    if (!would_collide(Vec())) {
                        return Vec();
                    }
                }
            }
        }
        
        // Try the desired velocity directly
        if (desired_v.norm() <= v_max && !would_collide(desired_v)) {
            return desired_v;
        }
        
        // If too fast, scale down to max speed
        Vec scaled_v = desired_v;
        if (scaled_v.norm() > v_max) {
            scaled_v = scaled_v.normalize() * v_max;
        }
        
        // Try progressively slower speeds
        for (double speed_factor = 1.0; speed_factor >= 0.2; speed_factor -= 0.2) {
            Vec test_v = scaled_v * speed_factor;
            if (!would_collide(test_v)) {
                return test_v;
            }
        }
        
        // Try stopping
        if (!would_collide(Vec())) {
            return Vec();
        }
        
        // Try perpendicular directions
        Vec to_target = (pos_tar - pos_cur).normalize();
        Vec perp = Vec(-to_target.y, to_target.x);
        
        for (double speed_factor = 0.4; speed_factor >= 0.1; speed_factor -= 0.1) {
            Vec perp_v = perp * v_max * speed_factor;
            if (!would_collide(perp_v)) {
                return perp_v;
            }
            
            Vec perp_v2 = -perp * v_max * speed_factor;
            if (!would_collide(perp_v2)) {
                return perp_v2;
            }
        }
        
        // Last resort: minimal movement
        for (int angle = 0; angle < 360; angle += 90) {
            double rad = angle * PI / 180.0;
            Vec test_v = Vec(cos(rad), sin(rad)) * v_max * 0.1;
            if (!would_collide(test_v)) {
                return test_v;
            }
        }
        
        // If everything fails, stop
        return Vec();
    }

public:

    Vec get_v_next() {
        /// TODO: You need to decide the speed of the robot at the next moment.
        ///       You can obtain information about the robot being processed in the member variable of class Controller.
        ///       You can obtain information about the other robot by accessing the interface of *monitor.
        /// Warning: You cannot use any static variable or global variable!
        ///          You should not try to output any information!
        ///          You cannot modify any code that is not allowed to be modified!
        ///          All illegal behavior will be voided.
        
        // Check if already at target
        Vec to_target = pos_tar - pos_cur;
        double dist_to_target = to_target.norm();
        
        if (dist_to_target < EPSILON) {
            return Vec(); // Already at target, stop
        }
        
        // Use shared memory for simple coordination (costs points but may help)
        int test_id = monitor->get_test_id();
        long long shared_info = monitor->use_share_info();
        
        // Simple coordination: use shared memory to indicate which robot should wait
        // Bit i represents whether robot i is waiting
        bool should_wait = false;
        if (shared_info & (1LL << id)) {
            should_wait = true;
        }
        
        // Check for immediate collision threats
        for (int i = 0; i < monitor->get_robot_number(); ++i) {
            if (i == id) continue;
            
            Vec other_pos = monitor->get_pos_cur(i);
            double current_dist = (pos_cur - other_pos).norm();
            double min_dist = r + monitor->get_r(i);
            
            // If very close to another robot, signal we should wait
            if (current_dist < min_dist * 1.8) {
                if (id > i) { // Higher ID robots wait for lower ID robots
                    should_wait = true;
                    // Signal that we're waiting
                    monitor->write_share_info(shared_info | (1LL << id));
                    break;
                }
            }
        }
        
        // If we should wait, try to stop
        if (should_wait) {
            if (!would_collide(Vec())) {
                return Vec();
            }
        }
        
        // Calculate desired velocity towards target
        Vec desired_v = to_target.normalize() * v_max;
        
        // Slow down when approaching target
        if (dist_to_target < v_max * TIME_INTERVAL * 3.0) {
            desired_v = to_target.normalize() * (dist_to_target / (TIME_INTERVAL * 3.0));
        }
        
        // Find safe velocity that avoids collisions
        return find_safe_velocity(desired_v);
    }
};


/////////////////////////////////
/// TODO: You can add any class or struct you need.
/////////////////////////////////


#endif //PPCA_SRC_HPP