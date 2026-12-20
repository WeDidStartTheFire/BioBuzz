package org.firstinspires.ftc.teamcode.hivetags;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.Locale;

/**
 * Scorability rules for hive cell targets, from the FTC AprilTag Clusters tech tip. A cluster
 * is scorable when its name matches the selected alliance (R or B prefix, ANY accepts both)
 * and its roll is within {@code maxRollDeg}, which keeps upside-down cells out.
 *
 * <p>The cluster percentage and decision margin filters are off by default. Cluster detections
 * always carry metadata; single detections do not when the library has no entry for the id.
 */
public class AprilTagTargeting {

    private AprilTagTargeting() {
    }

    public static boolean isScorable(AprilTagDetection detection, AprilTagConfig config) {
        if (detection == null || detection.ftcPose == null) {
            return false;
        }

        if (Math.abs(detection.ftcPose.roll) > config.maxRollDeg) {
            return false;
        }

        if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null) {
                return false;
            }
            if (cluster.percentClusterFound < config.minClusterPercent) {
                return false;
            }
            // Cluster detections always have metadata, so the alliance check always applies.
            return allianceOk(cluster.metadata.name, config.alliance);
        }

        if (detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
            if (single.decisionMargin < config.minDecisionMargin) {
                return false;
            }
            // Unknown ids have null metadata, so there is no alliance to reject on.
            if (single.metadata != null && !allianceOk(single.metadata.name, config.alliance)) {
                return false;
            }
            return true;
        }

        return false;
    }

    static boolean allianceOk(String name, String alliance) {
        if (alliance == null || alliance.equals("ANY") || name == null || name.isEmpty()) {
            return true;
        }
        char hint = Character.toUpperCase(name.charAt(0));
        if (hint != 'R' && hint != 'B') {
            return true; // unprefixed names are not filtered
        }
        return hint == alliance.charAt(0);
    }

    public static AprilTagDetection bestTarget(List<AprilTagDetection> detections, AprilTagConfig config) {
        AprilTagDetection best = null;
        double bestRange = Double.MAX_VALUE;
        if (detections == null) {
            return null;
        }
        for (AprilTagDetection d : detections) {
            if (isScorable(d, config) && d.ftcPose.range < bestRange) {
                best = d;
                bestRange = d.ftcPose.range;
            }
        }
        return best;
    }

    /**
     * Explains the closest detection, since that is the one a driver is watching. "No tags in view"
     * would be wrong when the alliance filter is hiding a visible tag.
     */
    public static String noTargetReason(List<AprilTagDetection> detections, AprilTagConfig config) {
        if (detections == null || detections.isEmpty()) {
            return "no tags in view";
        }
        AprilTagDetection nearest = null;
        for (AprilTagDetection d : detections) {
            if (d != null && d.ftcPose != null
                    && (nearest == null || d.ftcPose.range < nearest.ftcPose.range)) {
                nearest = d;
            }
        }
        if (nearest == null) {
            return "tags seen but none had a pose";
        }
        String name = labelOf(nearest);
        if (Math.abs(nearest.ftcPose.roll) > config.maxRollDeg) {
            return String.format(Locale.US, "%s: roll %.0f deg is past the %.0f deg limit - "
                    + "the cell looks upside down", name, nearest.ftcPose.roll, config.maxRollDeg);
        }
        if (nearest instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) nearest;
            if (cluster.metadata == null) {
                return name + ": the SDK has no metadata for this cluster";
            }
            if (cluster.percentClusterFound < config.minClusterPercent) {
                return String.format(Locale.US, "%s: %d%% of the cluster visible, min is %d%%",
                        name, cluster.percentClusterFound, config.minClusterPercent);
            }
            if (!allianceOk(cluster.metadata.name, config.alliance)) {
                return name + ": " + allianceMismatch(cluster.metadata.name, config.alliance);
            }
        } else if (nearest instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) nearest;
            if (single.decisionMargin < config.minDecisionMargin) {
                return String.format(Locale.US, "%s: decision margin %.0f, min is %.0f",
                        name, single.decisionMargin, config.minDecisionMargin);
            }
            if (single.metadata != null && !allianceOk(single.metadata.name, config.alliance)) {
                return name + ": " + allianceMismatch(single.metadata.name, config.alliance);
            }
        }
        return name + ": nothing scorable, and no rule explains it - report this";
    }

    private static String labelOf(AprilTagDetection d) {
        if (d instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) d;
            return cluster.metadata == null ? "cluster" : cluster.metadata.name;
        }
        if (d instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) d;
            return "tag " + single.id + (single.metadata == null ? "" : " " + single.metadata.name);
        }
        return "tag";
    }

    private static String allianceMismatch(String name, String alliance) {
        char hint = Character.toUpperCase(name.charAt(0));
        String mine = alliance == null ? "any" : alliance.toLowerCase(Locale.US);
        return mine + " alliance filter, this one is " + (hint == 'R' ? "red" : "blue");
    }
}
