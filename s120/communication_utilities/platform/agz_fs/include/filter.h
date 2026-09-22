#pragma once

#include "autonomous_utilities.hpp"

double cumulativeMovingAverageFilter(double old_est, double new_data, double data_size) {
    double new_est = old_est + (new_data - old_est) / (data_size + 1);
    return new_est;
}

double movingAverageFilterWithoutMinMax(std::vector<double> &x) {
    double max = x[0];
    double min = x[0];
    double sum = x[0];
    for (int i = 1; i < x.size(); ++i) {
        sum += x[i];
        if(x[i] > max) max = x[i];
        if(x[i] < min) min = x[i];
    }
    sum=(sum - max - min) / (x.size() - 2);
    return sum;
}

class ValueFilter {
public:

    ValueFilter() = delete;

    explicit ValueFilter(int filter_size = 6): filter_size_(filter_size) {
        values.resize(filter_size);
        for (int i = 0; i < values.size(); ++i) {
            values[i] = 0;
        }
        value_fil = 0;
    }

    void update(const double new_value) {
        for (int i = 0; i < values.size() - 1; ++i) {
            values[i + 1] = values[i];
        }
        values[0] = new_value;
        value_fil = movingAverageFilterWithoutMinMax(values);
    }

    double getValue() {
        return value_fil;
    }

    int getFilterSize() {
        return filter_size_;
    }

private:
    std::vector<double> values{};
    int filter_size_{};
    double value_fil{};
};

class VelAccFilter {
public:

    VelAccFilter() = delete;

    explicit VelAccFilter(const int filter_size = 6, const int vel_hist_size = 4): 
        filter_size_(filter_size),
        vel_hist_size_(vel_hist_size) {
        
        vel_filter.resize(filter_size);
        acc_filter.resize(filter_size);
        vel_hist.resize(vel_hist_size);
        time_hist.resize(vel_hist_size);
        for (int i = 0; i < vel_filter.size(); ++i) {
            vel_filter[i] = 0;
        }
        for (int i = 0; i < acc_filter.size(); ++i) {
            acc_filter[i] = 0;
        }
        for (int i = 0; i < vel_hist.size(); ++i) {
            vel_hist[i] = 0;
        }
        for (int i = 0; i < time_hist.size(); ++i) {
            time_hist[i] = 0;
        }
    }

    void update(double vel, int64_t now_ns) {

        // fmt::print("[Filter] update started.\n"); 
    
        // update vel hist
        for (int i = vel_hist.size() - 1; i > 0; --i) {
            vel_hist[i] = vel_hist[i - 1];
        }
        vel_hist[0] = vel;

        // for (int i = 0; i < vel_hist.size(); ++i) {
        //     fmt::print("[Filter] vel_hist[{}]: {:.2f}\n", i, vel_hist[i]); 
        // }

        for (int i = time_hist.size() - 1; i > 0; --i) {
            time_hist[i] = time_hist[i - 1];
        }
        time_hist[0] = now_ns;

        // for (int i = 0; i < time_hist.size(); ++i) {
        //     fmt::print("[Filter] time_hist[{}]: {:.2f}\n", i, time_hist[i]); 
        // }

        // filter velocity
        for (int i = vel_filter.size() - 1; i > 0; --i) {
            vel_filter[i] = vel_filter[i - 1];
        }
        vel_filter[0] = vel;
        // vel_filter[0]=vel_filter[1];
        // vel_filter[1]=vel_filter[2];
        // vel_filter[2]=vel_filter[3];
        // vel_filter[3]=vel_filter[4];
        // vel_filter[4]=vel_filter[5];
        // vel_filter[5]=vel;
        vel_new = movingAverageFilterWithoutMinMax(vel_filter);
        // for (int i = 0; i < vel_filter.size(); ++i) {
        //     fmt::print("[Filter] vel_filter[{}]: {:.2f}\n", i, vel_filter[i]); 
        // }

        // filter acceleration
        double dt = (time_hist[0] - time_hist[vel_hist_size_ - 1]) * 1e-9;
        double acc_est = (vel_hist[0] - vel_hist[vel_hist_size_ - 1]) / dt;
        // fmt::print("[Filter] acc_est: {:.3f}\n", acc_est);
        for (int i = acc_filter.size() - 1; i > 0; --i) {
            acc_filter[i] = acc_filter[i - 1];
        }
        acc_filter[0] = acc_est;
        // acc_filter[0]=acc_filter[1];
        // acc_filter[1]=acc_filter[2];
        // acc_filter[2]=acc_filter[3];
        // acc_filter[3]=acc_filter[4];
        // acc_filter[4]=acc_filter[5];
        // acc_filter[5]=acc_est;
        acc_new = movingAverageFilterWithoutMinMax(acc_filter);
        // for (int i = 0; i < vel_hist.size(); ++i) {
        //     fmt::print("[Filter] vel_hist[{}]: {:.2f}\n", i, vel_hist[i]); 
        // }
    }

    double getVel() {
        return vel_new;
    }

    double getAcc() {
        return acc_new;
    }

    int getFilterSize() {
        return filter_size_;
    }

    int getVelHistSize() {
        return vel_hist_size_;
    }

private:
    const int filter_size_{};
    const int vel_hist_size_{};
    std::vector<double> vel_filter{};
    std::vector<double> acc_filter{};
    std::vector<double> vel_hist{};
    std::vector<double> time_hist{};
    double vel_new{};
    double acc_new{};
};

class VelAccFilterSimple {
public:

    VelAccFilterSimple() = delete;

    explicit VelAccFilterSimple(const int filter_size = 6): filter_size_(filter_size) {
        last_ns = 0;
        last_vel = 0;
        vel_new = 0;
        acc_new = 0;
    }

    void update(double vel, int64_t now_ns) {

        vel_new = cumulativeMovingAverageFilter(vel_new, vel, filter_size_);

        double dt = (now_ns - last_ns) * 1e-9;
        double dv = vel - last_vel;
        double acc = dv / dt;

        acc_new = cumulativeMovingAverageFilter(acc_new, acc, filter_size_);

        last_vel = vel;
        last_ns = now_ns;
    }

    double getVel() {
        return vel_new;
    }

    double getAcc() {
        return acc_new;
    }

    int getFilterSize() {
        return filter_size_;
    }

private:
    int filter_size_{};
    double last_ns{};
    double last_vel{};
    double vel_new{};
    double acc_new{};
};

