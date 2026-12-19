package org.team100.lib.localization.gtsam;

import java.util.Collection;

import gtsam.Key;
import gtsam.NonlinearFactorGraph;
import gtsam.Pose2;
import gtsam.Pose3;
import gtsam.PriorFactor;
import gtsam.Values;
import gtsam.Vector;
import gtsam.Vector1;
import gtsam.Vector3;
import gtsam.shared_ptr;
import gtsam.noiseModel.Diagonal;

public class Priors {
    /**
     * For the pose prior, which makes the solver not freak out about indeterminacy.
     */
    private static shared_ptr<Diagonal> posePriorSigma = Diagonal.Sigmas(
            new Vector3(10, 10, 10));

    private static shared_ptr<Diagonal> pose3PriorSigma = Diagonal.Sigmas(
            new Vector(new double[] { 10, 10, 10, 10, 10, 10 }));

    // at 50hz the pose shouldn't move more than 0.1m per update
    private static shared_ptr<Diagonal> poseSmootherSigma = Diagonal.Sigmas(
            new Vector3(0.1, 0.1, 0.1));

    /** Bias prior is very soft, we have no idea. */
    private static shared_ptr<Diagonal> biasPriorSigma = Diagonal.Sigmas(new Vector1(1));
    private static shared_ptr<Diagonal> biasPriorSigma3d = Diagonal.Sigmas(new Vector3(1, 1, 1));

    /** Bias should be very smooth. */
    private static shared_ptr<Diagonal> biasSmootherSigma = Diagonal.Sigmas(new Vector1(0.1));

    /**
     * Add a weak prior to help the model converge.
     */
    static void posePrior(NonlinearFactorGraph m_newFactors, Key x, Pose2 p) {
        m_newFactors.add(PriorFactor.PriorFactorPose2(x, p, posePriorSigma));
    }

    static void pose3Prior(NonlinearFactorGraph m_newFactors, Key x, Pose3 p) {
        m_newFactors.add(PriorFactor.PriorFactorPose3(x, p, pose3PriorSigma));
    }

    static void poseSmoother(NonlinearFactorGraph m_newFactors, Key x, Pose2 p) {
        m_newFactors.add(PriorFactor.PriorFactorPose2(x, p, poseSmootherSigma));
    }

    static void biasPrior(NonlinearFactorGraph m_newFactors, Key b, double bias) {
        m_newFactors.add(PriorFactor.PriorFactorDouble(b, bias, biasPriorSigma));
    }

    static void biasPrior3d(NonlinearFactorGraph m_newFactors, Key b, Vector3 bias) {
        m_newFactors.add(PriorFactor.PriorFactorVector3(b, bias, biasPriorSigma3d));
    }

    static void biasSmoother(NonlinearFactorGraph m_newFactors, Key b, double bias) {
        m_newFactors.add(PriorFactor.PriorFactorDouble(b, bias, biasSmootherSigma));
    }

    /**
     * For each new timestamp, add a prior.
     */
    static void priors(
            Values m_result,
            Collection<Double> timestamps,
            NonlinearFactorGraph newFactors,
            Values newValues) {
        for (double timestamp : timestamps) {
            Key x = Keys.poseKey(timestamp);
            if (!newValues.exists(x) && !m_result.exists(x)) {
                Priors.posePrior(newFactors, x, new Pose2());
            }
        }
    }
}
