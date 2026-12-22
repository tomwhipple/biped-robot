// gaitplay::Track -- the on-board gait track behind `track` (#297 B2), and the phase -> support mapping
// the stance trim shares with a policy's gait clock.
#include "gaitplay/track.h"

#include <math.h>
#include <string.h>

#include "test_util.h"

using gaitplay::Frame;
using gaitplay::Sample;
using gaitplay::State;
using gaitplay::Track;

namespace {

Frame frame(uint32_t t, int16_t base, float phi, uint8_t flags = 0) {
    Frame f;
    f.t_ms = t;
    for (int j = 0; j < gaitplay::kJoints; ++j) f.q[j] = static_cast<int16_t>(base + j);
    f.phi = phi;
    f.flags = flags;
    return f;
}

void testParseFormatRoundTrip() {
    Frame f = frame(1100, 2000, 1.0f, gaitplay::kLift | gaitplay::kStepEnd);
    char hex[43];
    gaitplay::formatFrame(f, 1000, hex);
    CHECK_EQ(strlen(hex), 42);
    Frame g;
    CHECK(gaitplay::parseFrame(hex, 1000, &g));
    CHECK_EQ(g.t_ms, 1100);
    for (int j = 0; j < gaitplay::kJoints; ++j) CHECK_EQ(g.q[j], f.q[j]);
    CHECK_NEAR(g.phi, 1.0f, 6.2832 / 256.0);
    CHECK_EQ(g.flags, f.flags);
    CHECK(!gaitplay::parseFrame("xyz", 0, &g));
    char bad[43];
    memcpy(bad, hex, 43);
    bad[10] = 'g';
    CHECK(!gaitplay::parseFrame(bad, 0, &g));
}

void testPassesThroughKeyframesAndAppendsWhilePlaying() {
    Track tr;
    CHECK(tr.add(frame(0, 1000, 0.0f)));
    CHECK(tr.add(frame(100, 1100, 0.3f)));
    CHECK(!tr.add(frame(100, 1200, 0.4f)));        // not after the last: refused
    CHECK(tr.start());
    Sample s;
    tr.sample(0, &s);
    CHECK_EQ(s.q[0], 1000);
    tr.sample(100, &s);                            // the last frame, nothing after it yet: held
    CHECK_EQ(s.q[0], 1100);
    // appended while playing: playback continues into it
    CHECK(tr.add(frame(200, 1300, 0.6f)));
    CHECK(tr.add(frame(300, 1400, 0.9f)));
    tr.sample(150, &s);
    CHECK(s.q[0] > 1100 && s.q[0] < 1300);
    tr.sample(200, &s);
    CHECK_EQ(s.q[0], 1300);
    CHECK_NEAR(s.phi, 0.6f, 1e-4);
    CHECK(tr.state() == State::kPlaying);
    // a linear ramp is reproduced exactly between interior keyframes
    Track lin;
    for (int k = 0; k < 6; ++k) CHECK(lin.add(frame(static_cast<uint32_t>(100 * k), static_cast<int16_t>(1000 + 100 * k), 0.0f)));
    CHECK(lin.start());
    for (uint32_t t = 0; t <= 300; t += 20) lin.sample(t, &s);
    CHECK_EQ(s.q[0], 1300);
    lin.sample(250, &s);
    CHECK_EQ(s.q[0], 1300);                        // monotone clock: an earlier time is not rewound
}

void testStopEndsAtStepEndThenRests() {
    Track tr;
    CHECK(tr.add(frame(0, 1000, 0.0f, gaitplay::kLift)));
    CHECK(tr.add(frame(100, 1100, 0.5f, gaitplay::kLift)));
    CHECK(tr.add(frame(200, 1200, 1.0f, gaitplay::kStepEnd)));
    Frame rest = frame(200, 900, 0.0f, gaitplay::kRest);
    CHECK(tr.add(rest));
    CHECK(tr.add(frame(300, 1300, 1.5f, gaitplay::kLift)));
    CHECK(tr.add(frame(400, 1400, 2.0f, gaitplay::kStepEnd)));
    CHECK(tr.start());
    Sample s;
    tr.sample(50, &s);
    CHECK(s.lift);
    tr.stop();
    CHECK(tr.state() == State::kStopping);
    CHECK(!tr.add(frame(500, 1500, 2.5f)));       // nothing is appended after a stop
    tr.sample(150, &s);
    CHECK(tr.state() == State::kStopping);
    tr.sample(200, &s);                            // the step end: resting toward the rest pose
    CHECK(s.step_end);
    CHECK(tr.state() == State::kResting);
    CHECK_EQ(tr.queued(), 0);                      // what was queued after the step end is dropped
    CHECK(tr.haveRest());
    tr.sample(200 + tr.restMs(), &s);
    CHECK(tr.state() == State::kDone);
    CHECK_EQ(s.q[0], 900);
    tr.sample(5000, &s);
    CHECK_EQ(s.q[0], 900);
    CHECK_EQ(tr.steps(), 1);
}

void testDryAtStepEndRestsAndDryMidStepHolds() {
    Track tr;
    CHECK(tr.add(frame(0, 1000, 0.0f)));
    CHECK(tr.add(frame(100, 1100, 0.5f, gaitplay::kStepEnd)));
    CHECK(tr.add(frame(100, 800, 0.0f, gaitplay::kRest)));
    CHECK(tr.start());
    Sample s;
    tr.sample(100, &s);
    CHECK(tr.state() == State::kResting);
    tr.sample(100 + tr.restMs() + 20, &s);
    CHECK_EQ(s.q[0], 800);
    Track mid;
    CHECK(mid.add(frame(0, 1000, 0.0f, gaitplay::kLift)));
    CHECK(mid.add(frame(100, 1100, 0.5f, gaitplay::kLift)));
    CHECK(mid.start());
    mid.sample(300, &s);
    CHECK(mid.state() == State::kPlaying);
    CHECK_EQ(s.q[0], 1100);
    CHECK(!s.lift);
}

void testSupportFromPhase() {
    using gaitplay::supportFromPhase;
    const float pi = 3.14159265f;
    CHECK_EQ(supportFromPhase(0.5f * pi, false).stance, 0);          // no lift: no support state
    CHECK_EQ(supportFromPhase(0.1f * pi, true).stance, 0);           // double support
    auto a = supportFromPhase(0.25f * pi + 0.01f, true);             // left swings: right stance, raising
    CHECK_EQ(a.stance, 'R');
    CHECK(a.progress < 0.1f);
    auto b = supportFromPhase(0.5f * pi, true);
    CHECK_EQ(b.stance, 'R');
    CHECK_NEAR(b.progress, 1.0f, 1e-6);
    CHECK(!b.lowering);
    auto c = supportFromPhase(0.7f * pi, true);
    CHECK(c.lowering);
    auto d = supportFromPhase(1.5f * pi, true);                      // right swings: left stance
    CHECK_EQ(d.stance, 'L');
    CHECK_EQ(supportFromPhase(NAN, true).stance, 0);
    // The policy path's walking gate at the run's stand band (obs::kStandBand): a slow command
    // inside the legacy 0.05 walks under a volume run's 0.0005; lift alone walks under either.
    const float slow[7] = {0.03f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f};
    const float lift[7] = {0.0f, 0.0f, 0.0f, 1.0f, 0.6f, 0.0f, 0.0f};
    const float zero[7] = {0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f};
    CHECK(!gaitplay::clockWalking(slow, 7, 0.05f));
    CHECK(gaitplay::clockWalking(slow, 7, 0.0005f));
    CHECK(gaitplay::clockWalking(lift, 7, 0.05f));
    CHECK(!gaitplay::clockWalking(zero, 7, 0.0005f));
}

// The lift gate's two hooks on the track: the next gate frame (its time and the stance side its phase leads
// into) and the abort to rest from a double support.
void testGateAheadAndAbortToRest() {
    Track tr;
    // a step end at 300 with its rest, then a gate frame at 700 (phase 0.7: sin > 0, the left foot swings, so
    // the stance is R), the lift-off after it
    CHECK(tr.add(frame(0, 1000, 0.0f)));
    CHECK(tr.add(frame(300, 1300, 0.7f, gaitplay::kStepEnd)));
    CHECK(tr.add(frame(300, 1250, 0.0f, gaitplay::kRest)));          // the rest of that step end
    CHECK(tr.add(frame(500, 1400, 0.6f)));
    CHECK(tr.add(frame(700, 1500, 0.7f, gaitplay::kGate)));
    CHECK(tr.add(frame(800, 1600, 0.8f, gaitplay::kLift)));
    CHECK(tr.add(frame(900, 1700, 0.9f, gaitplay::kLift)));
    CHECK(tr.start());
    uint32_t tg = 0;
    char side = 0;
    CHECK(!tr.gateAhead(699, &tg, &side));                           // not reached yet
    CHECK(tr.gateAhead(700, &tg, &side));
    CHECK_EQ(tg, 700);
    CHECK_EQ(side, 'R');
    Sample s;
    tr.sample(650, &s);
    CHECK(tr.gateAhead(700, &tg, &side));
    tr.sample(700, &s);                                              // the frame is passed: gone from the queue
    CHECK(!tr.gateAhead(5000, &tg, &side));
    CHECK(tr.state() == State::kPlaying);
    CHECK(tr.abortToRest(700) == State::kResting);                   // from the goals it holds now ...
    CHECK(tr.add(frame(1000, 1, 0.0f)) == false);                    // ... and the track takes no more frames
    tr.sample(700, &s);
    CHECK_EQ(s.q[0], 1500);                                           // t = 0 of the move: where it was
    tr.sample(700 + tr.restMs() / 2, &s);
    CHECK(s.q[0] < 1500 && s.q[0] > 1250);
    CHECK(tr.sample(700 + tr.restMs(), &s) == State::kDone);
    CHECK_EQ(s.q[0], 1250);                                           // the rest pose of the step end at 300
    // no step end passed: nothing to rest to, the goals hold
    Track t2;
    CHECK(t2.add(frame(0, 1000, 0.0f)));
    CHECK(t2.add(frame(100, 1100, 0.7f, gaitplay::kGate)));
    CHECK(t2.add(frame(200, 1200, 0.8f)));
    CHECK(t2.start());
    t2.sample(100, &s);
    CHECK(t2.abortToRest(100) == State::kDone);
    t2.sample(150, &s);
    CHECK_EQ(s.q[0], 1100);
    // not playing: no-op
    Track t3;
    CHECK(t3.abortToRest(0) == State::kIdle);
    CHECK_EQ(gaitplay::liftStance(0.7f), 'R');
    CHECK_EQ(gaitplay::liftStance(3.8f), 'L');
    CHECK_EQ(gaitplay::liftStance(NAN), 0);
}

// The arm channel (#84 step 2): 54-digit frames carry the 4 arm goals after the legs; a track is all one kind.
Frame armFrame(uint32_t t, int16_t base, int16_t arm, uint8_t flags = 0) {
    Frame f = frame(t, base, 0.0f, flags);
    for (int j = 0; j < gaitplay::kArmJoints; ++j) f.q[gaitplay::kJoints + j] = static_cast<int16_t>(arm + 10 * j);
    f.arms = true;
    return f;
}

void testArmFrameRoundTrip() {
    CHECK_EQ(strcmp(gaitplay::kArmJointNames[0], "R_shoulder"), 0);
    CHECK_EQ(strcmp(gaitplay::kArmJointNames[3], "L_elbow"), 0);
    Frame f = armFrame(1100, 2000, 3000, gaitplay::kStepEnd);
    char hex[55];
    gaitplay::formatFrame(f, 1000, hex);
    CHECK_EQ(strlen(hex), 54);
    Frame g;
    CHECK(gaitplay::parseFrame(hex, 1000, &g));
    CHECK(g.arms);
    CHECK_EQ(g.t_ms, 1100);
    for (int j = 0; j < gaitplay::kMaxJoints; ++j) CHECK_EQ(g.q[j], f.q[j]);
    // its first 42 digits are the leg frame of the same goals, byte for byte
    Frame legs = f;
    legs.arms = false;
    char hl[55];
    gaitplay::formatFrame(legs, 1000, hl);
    CHECK_EQ(strlen(hl), 42);
    CHECK_EQ(strncmp(hl, hex, 42), 0);
    Frame h;
    CHECK(gaitplay::parseFrame(hl, 1000, &h));
    CHECK(!h.arms);
    for (int j = 0; j < gaitplay::kJoints; ++j) CHECK_EQ(h.q[j], f.q[j]);
    // any other length is malformed
    hex[53] = 0;
    CHECK(!gaitplay::parseFrame(hex, 0, &g));
    char longer[57];
    gaitplay::formatFrame(f, 1000, longer);
    longer[54] = '0';
    longer[55] = 0;
    CHECK(!gaitplay::parseFrame(longer, 0, &g));
}

void testArmTrackRefusesAMixAndInterpolatesTheArms() {
    Track tr;
    CHECK(!tr.arms());
    CHECK_EQ(tr.joints(), gaitplay::kJoints);
    CHECK(tr.add(armFrame(0, 1000, 3000)));
    CHECK(tr.arms());
    CHECK_EQ(tr.joints(), gaitplay::kMaxJoints);
    CHECK(tr.mixes(frame(100, 1100, 0.0f)));
    CHECK(!tr.add(frame(100, 1100, 0.0f)));             // a leg frame on an arm track: refused
    CHECK_EQ(tr.queued(), 1);
    CHECK(tr.add(armFrame(100, 1100, 3100)));
    CHECK(tr.add(armFrame(200, 1200, 3200, gaitplay::kStepEnd)));
    CHECK(tr.start());
    Sample s;
    tr.sample(0, &s);
    CHECK_EQ(s.q[0], 1000);
    CHECK_EQ(s.q[gaitplay::kJoints], 3000);
    CHECK_EQ(s.q[gaitplay::kJoints + 3], 3030);
    tr.sample(150, &s);
    // arms interpolate exactly like the legs: the same offset from the same Catmull-Rom
    CHECK_EQ(s.q[gaitplay::kJoints] - 3000, s.q[0] - 1000);
    CHECK(s.q[gaitplay::kJoints] > 3100 && s.q[gaitplay::kJoints] < 3200);
    // the last frame is a step end with no rest pose: done, holding it, arms included
    CHECK(tr.sample(250, &s) == State::kDone);
    CHECK_EQ(s.q[gaitplay::kJoints + 1], 3210);
    tr.sample(400, &s);
    CHECK_EQ(s.q[gaitplay::kJoints + 2], 3220);
    // a leg track refuses an arm frame; clear() forgets the kind
    Track t2;
    CHECK(t2.add(frame(0, 1000, 0.0f)));
    CHECK(!t2.add(armFrame(100, 1100, 3000)));
    t2.clear();
    CHECK(t2.add(armFrame(0, 1000, 3000)));
    // rest frames decide the kind too, and rest with the arms
    Track t3;
    CHECK(t3.add(armFrame(0, 1000, 3000)));
    CHECK(t3.add(armFrame(100, 1100, 3100, gaitplay::kStepEnd)));
    CHECK(!t3.add(frame(100, 1050, 0.0f, gaitplay::kRest)));
    Frame r = armFrame(100, 1050, 2500, gaitplay::kRest);
    CHECK(t3.add(r));
    CHECK(t3.start());
    CHECK(t3.sample(100, &s) == State::kResting);
    t3.sample(100 + t3.restMs(), &s);
    CHECK_EQ(s.q[0], 1050);
    CHECK_EQ(s.q[gaitplay::kJoints], 2500);
}

void testLegTrackUnchangedByTheArmChannel() {
    // the same leg frames through a track that has never seen an arm frame sample as they always did: the
    // arm slots are not touched
    Track tr;
    CHECK(tr.add(frame(0, 1000, 0.0f)));
    CHECK(tr.add(frame(100, 1100, 0.3f)));
    CHECK(tr.add(frame(200, 1300, 0.6f, gaitplay::kStepEnd)));
    CHECK(tr.start());
    Sample s;
    for (int j = gaitplay::kJoints; j < gaitplay::kMaxJoints; ++j) s.q[j] = -7;
    for (uint32_t t = 0; t <= 300; t += 20) {
        tr.sample(t, &s);
        for (int j = gaitplay::kJoints; j < gaitplay::kMaxJoints; ++j) CHECK_EQ(s.q[j], -7);
    }
    CHECK_EQ(s.q[0], 1300);
}

}  // namespace

int main() {
    testParseFormatRoundTrip();
    testPassesThroughKeyframesAndAppendsWhilePlaying();
    testStopEndsAtStepEndThenRests();
    testDryAtStepEndRestsAndDryMidStepHolds();
    testSupportFromPhase();
    testGateAheadAndAbortToRest();
    testArmFrameRoundTrip();
    testArmTrackRefusesAMixAndInterpolatesTheArms();
    testLegTrackUnchangedByTheArmChannel();
    return testutil::report("gaitplay");
}
