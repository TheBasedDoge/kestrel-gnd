// Predictive MCS shadow (radio/predict_mcs.hpp): margin history
// slope, candidate rules A/B/C, input validity. Log-only scoring;
// nothing here actuates.
#include "radio/predict_mcs.hpp"

#include <cmath>
#include <cstdio>

static int checks, failures;
#define CHECK(c) do { checks++; if (!(c)) { failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

using namespace predict;

static Sample sample(double margin, double slope, double resent = 0,
                     double fec = 0, bool fec_valid = false) {
    Sample s;
    s.valid = true;
    s.margin_db = margin;
    s.slope_db_s = slope;
    s.slope_valid = true;
    s.resent_rate = resent;
    s.fec = fec;
    s.fec_valid = fec_valid;
    return s;
}

int main() {
    // Slope: -1 dB per 100 ms = -10 dB/s, least squares exact.
    {
        History h;
        double slope = 0;
        CHECK(!h.slope(slope));
        for (int i = 0; i < 6; i++) h.push(i * 100, 10.0 - i);
        CHECK(h.slope(slope) && std::fabs(slope + 10.0) < 1e-9);
        // Reset (label/bw change) clears it.
        h.reset();
        CHECK(h.size() == 0 && !h.slope(slope));
        // Too few / too short a span cannot say.
        h.push(0, 5); h.push(100, 4); h.push(200, 3);
        CHECK(!h.slope(slope));
        h.push(300, 2);
        CHECK(h.slope(slope) && std::fabs(slope + 10.0) < 1e-9);
        // Points older than 500 ms fall out of the window.
        History h2;
        for (int i = 0; i < 5; i++) h2.push(i * 100, 20.0);  // flat, old
        for (int i = 0; i < 5; i++) h2.push(1000 + i * 100, 10.0 - i);
        CHECK(h2.slope(slope) && std::fabs(slope + 10.0) < 1e-9);
    }
    // Rules A/B/C.
    CHECK(fires(kRules[0], sample(3.9, -4.1, 0.01)));
    CHECK(!fires(kRules[0], sample(3.9, -4.1, 0)));        // needs resent
    CHECK(!fires(kRules[0], sample(4.0, -5, 0.01)));       // margin not <
    CHECK(!fires(kRules[0], sample(3, -4.0, 0.01)));       // slope not <
    CHECK(fires(kRules[1], sample(1.9, -2.1)));
    CHECK(!fires(kRules[1], sample(2.1, -9)));
    CHECK(fires(kRules[2], sample(5.9, -6.1, 0.01)));
    CHECK(fires(kRules[2], sample(5.9, -6.1, 0, 0.02, true)));   // fec corroborates
    CHECK(!fires(kRules[2], sample(5.9, -6.1, 0, 0.02, false))); // stale fec does not
    CHECK(!fires(kRules[2], sample(5.9, -6.1, 0, 0.01, true)));
    // Invalid sample / slope never fires.
    {
        Sample s = sample(0, -20, 1);
        s.valid = false;
        CHECK(!fires(kRules[1], s));
        s.valid = true; s.slope_valid = false;
        CHECK(!fires(kRules[1], s));
    }
    // Input validity.
    CHECK(margin_inputs_valid(140, 6));
    CHECK(!margin_inputs_valid(0, 6));
    CHECK(!margin_inputs_valid(140, -99));
    CHECK(fec_usable(420, 500));
    CHECK(!fec_usable(420, 1001));    // stale: no age flag on source
    CHECK(!fec_usable(9900, 0));      // bogus ~100%
    CHECK(!fec_usable(-1, 0));

    printf("%d checks, %d failed\n", checks, failures);
    return failures != 0;
}
