#ifndef BR_SIM_RNG_HPP
#define BR_SIM_RNG_HPP
// Small fixed RNG: mt19937_64 with own distributions, same seed = same result on any
// libstdc++

#include <cmath>
#include <cstdint>
#include <random>

namespace brsim {

uint64_t splitmix64(uint64_t x);

class Rng {
	public:
	explicit Rng(uint64_t seed = 1) : g_(splitmix64(seed)){}
	// Uniform in [0, 1).
	double u(){ return static_cast<double>(g_() >> 11) * (1.0 / 9007199254740992.0); }
	// Standard normal (Box-Muller, one draw pair per call).
	double normal(){
		double u1 = u();
		if(u1 < 1e-300) u1 = 1e-300;
		return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * 3.14159265358979323846 * u());
	}
	// Exponential with the given rate (events/s). +inf if rate <= 0 (still uses one draw).
	double expo(double rate){
		const double x = u();
		return rate > 0.0 ? -std::log(1.0 - x) / rate : INFINITY;
	}
	// Mean-preserving lognormal factor: exp(sigma * N - sigma^2 / 2). Always uses one normal
	// draw, so streams stay in step when the noise scale changes (common random numbers).
	double lognormal(double sigma){
		const double n = normal();
		return sigma > 0.0 ? std::exp(sigma * n - 0.5 * sigma * sigma) : 1.0;
	}
	// Bernoulli(p); always consumes one draw.
	bool bern(double p){
		const double x = u();
		return p > 0.0 && x < p;
	}
	// Uniform integer in [0, n).
	int index(int n){ return n <= 1 ? (u(), 0) : static_cast<int>(u() * n) % n; }

	private:
	std::mt19937_64 g_;
};
} // namespace brsim

#endif
