package org.firstinspires.ftc.teamcode.hivetags;

import android.util.Size;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMemberMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.lang.reflect.Field;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * AprilTag detection with a live tuning dashboard, for a USB webcam or a
 * Limelight 3A.
 *
 * <p>
 * Open the address printed in the Driver Station telemetry from a laptop on the
 * robot's network, or use {@code adb reverse tcp:8080 tcp:8080} over USB. The
 * dashboard serves detections as JSON and changes exposure, gain, decimation,
 * pose solver, resolution and the targeting rules without a redeploy. If port
 * 8080 is taken, the next free port is used.
 *
 * <p>
 * Requires FTC SDK 12.0 or newer (AprilTag clusters).
 */
@TeleOp(name = "AprilTag Dashboard", group = "Vision")
public class AprilTagDashboardOpMode extends OpMode implements AprilTagDashboardServer.Backend {

    private AprilTagConfig config;
    private AprilTagProcessor aprilTag;
    private UpsideDownFlipProcessor flipProcessor;
    private MjpegFrameGrabber frameGrabber;
    private VisionPortal portal;
    /**
     * Non-null while the Limelight is the source. It is polled directly, with no
     * VisionPortal.
     */
    private Limelight3A limelight;
    private String lastCameraMode = AprilTagConfig.MODE_WEBCAM;
    private int lastPollHzApplied = -1;
    /**
     * Pipeline slot last sent to the Limelight, or MIN_VALUE if none has been sent
     * yet.
     */
    private int lastPipelineApplied = Integer.MIN_VALUE;
    /**
     * Limits pipeline corrections to one a second, so a camera that keeps drifting
     * off its pipeline does not cost an HTTP call every loop.
     */
    private long lastPipelineSwitchNanos;
    private static final long PIPELINE_RETRY_NANOS = 1_000_000_000L;
    /**
     * Telemetry is cleared on every update, so this line is re-added each loop
     * instead of printed once in init().
     */
    private String dashboardLine = "";
    private AprilTagDashboardServer server;
    private List<AprilTagDetection> latestDetections = java.util.Collections.emptyList();

    private volatile String latestState = "{\"camState\":\"INIT\",\"detections\":[],\"config\":null}";
    private volatile String lastError = "";
    /** Outcome of the last "push tag size" press, shown on the dashboard. */
    private volatile String llSync = "";
    /**
     * Latest Limelight result. The active pipeline shown on the dashboard is read
     * from it.
     */
    private LLResult lastLLResult;

    /** Name of the camera the portal actually opened, for the dashboard and telemetry. */
    private String cameraUsedName = "";
    private long loopMs;
    private long lastLoopNanos;
    private int lastResolution = -1;
    private String lastCameraName = "";
    private boolean lastLiveView = true;
    private boolean pendingCameraApply = true;
    private long lastExposureApplied = Long.MIN_VALUE;
    private int lastGainApplied = Integer.MIN_VALUE;
    private long cachedExpMin = 0;
    private long cachedExpMax = 0;
    private int cachedGainMin = 0;
    private int cachedGainMax = 0;
    private boolean cameraControlsProbed = false;
    private static final ExposureControl.Mode[] AUTO_EXPOSURE_MODES = {
            ExposureControl.Mode.Auto, ExposureControl.Mode.ContinuousAuto,
            ExposureControl.Mode.AperturePriority, ExposureControl.Mode.ShutterPriority};
    /** How long a freshly built portal gets to reach STREAMING before the ladder retries. */
    private static final long STREAM_RETRY_NANOS = 4_000_000_000L;
    private String lastFocusApplied = "";
    private double lastFocusLengthApplied = Double.NaN;
    private boolean expSupported = false;
    private String expModesSupported = "";
    private String expModeActual = "";
    private long expActualUs = -1;
    private boolean gainSupported = false;
    private boolean focusSupported = false;
    private String focusModesSupported = "";
    private String focusModeActual = "";
    private double cachedFocusMin = Double.NaN;
    private double cachedFocusMax = Double.NaN;
    private double focusActual = Double.NaN;
    private String cameraControlStatus = "";
    /** Index into AprilTagConfig.streamLadder(...) for the portal currently built. */
    private int ladderIndex = 0;
    private boolean ladderExhausted = false;
    private boolean streamingOk = false;
    private long portalBuiltNanos = 0;
    private int activeResolution = 1;
    private int activeStreamFormat = AprilTagConfig.STREAM_MJPEG;
    private int lastStreamFormat = -1;
    private String resUsed = "";
    private String fmtUsed = "";

    @Override
    public void init() {
        config = createConfig();
        lastCameraMode = config.cameraMode;
        if (config.isLimelight()) {
            startLimelight();
        } else {
            aprilTag = createProcessor();
            rebuildPortal();
        }

        try {
            server = new AprilTagDashboardServer(this);
            String where = "Dashboard: http://" + AprilTagDashboardServer.firstLanIp()
                    + ":" + server.port();
            if (server.port() != AprilTagDashboardServer.PORT) {
                where += "  (port " + AprilTagDashboardServer.PORT + " was taken - on a Control Hub"
                        + " that is OnBot Java)";
            }
            dashboardLine = where;
            telemetry.addLine(where);
        } catch (IOException e) {
            lastError = "dashboard server failed: " + e;
            telemetry.addLine(lastError);
        }
        // The portal is built before the server exists, so the grabber is pointed at it
        // here.
        if (frameGrabber != null) {
            frameGrabber.setServer(server);
        }
    }

    @Override
    public void init_loop() {
        if (!dashboardLine.isEmpty()) {
            telemetry.addLine(dashboardLine);
        }
        try {
            latestState = buildStateJson();
        } catch (Throwable e) {
            lastError = describeFailure("state", e);
        }
    }

    @Override
    public void loop() {
        try {
            loopOnce();
        } catch (Throwable e) {
            // Throwable, not Exception: a mismatched SDK surfaces as NoClassDefFoundError,
            // and a webcam
            // that drops mid-stream or a control it refuses must not end the OpMode either.
            lastError = describeFailure("loop", e);
        }
    }

    /**
     * Formats a failure for the dashboard, e.g. "loop:
     * java.lang.NoClassDefFoundError: ... &lt;- AprilTagTargeting.isScorable:31".
     * An Error often has no message, so the throw site is what identifies the
     * fault.
     */
    private static String describeFailure(String where, Throwable e) {
        StringBuilder sb = new StringBuilder(where).append(": ").append(e);
        StackTraceElement[] frames = e.getStackTrace();
        for (int i = 0; frames != null && i < frames.length && i < 3; i++) {
            StackTraceElement f = frames[i];
            sb.append(" <- ").append(shortClass(f.getClassName())).append('.').append(f.getMethodName()).append(
                    ':'
            ).append(f.getLineNumber());
        }
        Throwable cause = e.getCause();
        if (cause != null && cause != e) {
            sb.append(" (caused by ").append(cause).append(')');
        }
        return sb.toString();
    }

    private static String shortClass(String className) {
        if (className == null) {
            return "?";
        }
        int dot = className.lastIndexOf('.');
        return dot < 0 ? className : className.substring(dot + 1);
    }

    private void loopOnce() {
        long now = System.nanoTime();
        if (lastLoopNanos != 0) {
            loopMs = (now - lastLoopNanos) / 1_000_000;
        }
        lastLoopNanos = now;

        if (config.consumeDirty()) {
            try {
                applyToVision();
                applyLimelightSettings();
                if (!config.cameraMode.equals(lastCameraMode)) {
                    switchSource();
                }
                if (config.consumePushTagSize()) {
                    syncTagSizeToLimelight(); // one HTTP round trip, made on the loop thread
                }
            } catch (Throwable e) {
                // A settings failure must not starve detection: fetchDetections()
                // below still runs every loop, and the error is shown on the
                // dashboard instead of masquerading as "no tags in view".
                lastError = describeFailure("apply settings", e);
            }
        }
        // Camera controls only exist once the stream is running.
        if (pendingCameraApply && portal != null) {
            try {
                if (portal.getCameraState() == VisionPortal.CameraState.STREAMING) {
                    applyCameraControls();
                    pendingCameraApply = false;
                }
            } catch (Throwable e) {
                lastError = describeFailure("camera controls", e);
                pendingCameraApply = false;
            }
        }

        try {
            checkStreamLadder();
        } catch (Throwable e) {
            lastError = describeFailure("stream check", e);
        }

        // The Limelight streams on its own, so the live view is pointed at the camera
        // while it is the source.
        updateStreamRelay();

        latestDetections = fetchDetections();
        keepLimelightPipeline();
        if (frameGrabber != null) {
            frameGrabber.setDetections(latestDetections);
        }
        latestState = buildStateJson();

        if (!dashboardLine.isEmpty()) {
            telemetry.addLine(dashboardLine);
        }
        telemetry.addData("cam", camStateText());
        telemetry.addData("camera", cameraUsedName);
        telemetry.addData("fps", currentFps());
        telemetry.addData("res/fmt", resUsed + " " + fmtUsed);
        if (!config.isLimelight()) {
            telemetry.addData("exp mode", expModeActual + " (want "
                    + (config.exposureUs < 0 ? "auto" : config.exposureUs + "us") + ")");
            telemetry.addData("focus", focusModeActual + " (want " + config.focusMode + ")");
        }
        telemetry.addData("loop ms", loopMs);
        telemetry.addData("tags seen", latestDetections.size());
        AprilTagDetection target = null;
        try {
            target = AprilTagTargeting.bestTarget(latestDetections, config);
            if (target != null) {
                telemetry.addLine("TARGET " + describe(target));
                telemetry.addData(
                        "range (in)",
                        String.format(Locale.US, "%.1f", target.ftcPose.range)
                );
                telemetry.addData(
                        "bearing (deg)",
                        String.format(Locale.US, "%.1f", target.ftcPose.bearing)
                );
                AprilTagDetection nearest = null;
                for (AprilTagDetection d : latestDetections) {
                    if (d.ftcPose != null
                            && (nearest == null || d.ftcPose.range < nearest.ftcPose.range)) {
                        nearest = d;
                    }
                }
                double hivePitch = nearest == null ? Double.NaN : nearest.ftcPose.pitch;
                boolean isTipped = AprilTagConfig.isTipped(
                        hivePitch, config.hiveBaselinePitchDeg,
                        config.hiveTippedThresholdDeg
                );
                telemetry.addData("tipped", isTipped);
            } else {
                telemetry.addLine(
                        "no scorable target - "
                                + AprilTagTargeting.noTargetReason(latestDetections, config)
                );
            }
            for (AprilTagDetection d : latestDetections) {
                telemetry.addLine(
                        (AprilTagTargeting.isScorable(d, config) ? "[ok] " : "[  ] ")
                                + describe(d)
                );
            }
        } catch (Throwable e) {
            // A telemetry failure should not end the run.
            lastError = describeFailure("telemetry", e);
            telemetry.addLine("telemetry readout failed - " + e);
        }
        if (!lastError.isEmpty()) {
            telemetry.addLine(lastError);
        }
        if (!llSync.isEmpty()) {
            telemetry.addLine("push tag size: " + llSync);
        }
    }

    /**
     * The only per-loop call that touches the camera stack. Unplugging a USB webcam
     * throws from here, so the failure is recorded and the dashboard keeps serving.
     */
    private List<AprilTagDetection> fetchDetections() {
        try {
            if (config.isLimelight()) {
                lastLLResult = limelight == null ? null : limelight.getLatestResult();
                return LimelightBridge.toDetections(lastLLResult, config);
            }
            lastLLResult = null;
            return aprilTag == null
                    ? java.util.Collections.emptyList()
                    : new java.util.ArrayList<>(aprilTag.getDetections());
        } catch (Throwable e) {
            lastError = describeFailure("camera", e);
            return java.util.Collections.emptyList();
        }
    }

    @Override
    public void stop() {
        if (server != null) {
            server.close();
            server = null;
        }
        if (frameGrabber != null) {
            frameGrabber.setServer(null);
        }
        if (portal != null) {
            portal.close();
            portal = null;
        }
        if (limelight != null) {
            try {
                limelight.stop();
            } catch (Exception ignored) {
            }
            try {
                limelight.close();
            } catch (Exception ignored) {
            }
            limelight = null;
        }
    }

    @Override
    public String snapshotJson() {
        return latestState;
    }

    @Override
    public void applyConfig(String jsonBody) {
        config.applyJson(jsonBody); // applied on the loop thread via consumeDirty()
    }

    /**
     * Starting configuration. Tests override it to start on the Limelight source,
     * which the dashboard cannot select before {@link #init()} has run.
     */
    protected AprilTagConfig createConfig() {
        return new AprilTagConfig();
    }

    /**
     * Separate from {@link #init()} so a JVM test can substitute a stub: {@code
     * easyCreateWithDefaults()} needs OpenCV's native library, which only exists on
     * the robot.
     */
    protected AprilTagProcessor createProcessor() {
        // Outline and ID stay on so the Driver Station live view shows which tag is
        // which; the dashboard's own MJPEG view draws its boxes from the same
        // detections in MjpegFrameGrabber.
        AprilTagProcessor processor = new AprilTagProcessor.Builder().setTagLibrary(perTagLibrary()).setDrawAxes(false).setDrawCubeProjection(
                false
        ).setDrawTagOutline(true).setDrawTagID(true).build();
        // Set detector defaults now, not only when the first loop applies the
        // config: the native detector starts at its own default decimation,
        // and detection should be full-rate from the first frame regardless.
        processor.setDecimation(1f);
        processor.setPoseSolver(AprilTagProcessor.PoseSolver.OPENCV_ITERATIVE);
        return processor;
    }

    /**
     * The webcam to open for a configured name. An exact Driver Station config
     * match wins; otherwise the (alphabetically first) configured webcam is
     * used instead of silently opening a built-in camera the robot may not
     * have — a Control Hub has no BACK camera, so the old fallback guaranteed
     * zero detections with nothing but a buried telemetry line to explain it.
     * Null when no webcam is configured at all.
     */
    static WebcamName resolveWebcam(
            com.qualcomm.robotcore.hardware.HardwareMap hardwareMap, String wanted) {
        if (hardwareMap == null) {
            return null;
        }
        try {
            WebcamName exact = hardwareMap.tryGet(WebcamName.class, wanted);
            if (exact != null) {
                return exact;
            }
        } catch (Throwable ignored) {
            // fall through to the configured-webcam list
        }
        try {
            java.util.List<WebcamName> all = hardwareMap.getAll(WebcamName.class);
            if (all != null && !all.isEmpty()) {
                java.util.List<WebcamName> sorted = new java.util.ArrayList<>(all);
                sorted.sort(java.util.Comparator.comparing(
                        w -> w.getDeviceName() == null ? "" : w.getDeviceName()));
                return sorted.get(0);
            }
        } catch (Throwable ignored) {
            // no webcams configured
        }
        return null;
    }

    /**
     * The webcam tag library with every field tag registered on its own.
     *
     * <p>
     * SDK 12 folds the four tags of a hive cell into one
     * {@link AprilTagClusterDetection}, which has a pose for the cell and no
     * corners. Registering each member as a plain tag makes the detector report
     * them separately, so the dashboard lists four rows and the live view has
     * corners to box. If the cluster metadata cannot be read, the stock library is
     * used and cells are reported whole.
     */
    static AprilTagLibrary perTagLibrary() {
        AprilTagLibrary gameLibrary = AprilTagGameDatabase.getCurrentGameTagLibrary();
        AprilTagLibrary.Builder builder = new AprilTagLibrary.Builder().setAllowOverwrite(true);
        builder.addTags(gameLibrary);
        try {
            for (AprilTagClusterMetadata cluster : gameLibrary.getAllClusters()) {
                java.util.List<?> members = clusterMembersOf(cluster);
                int index = 0;
                for (Object member : members) {
                    AprilTagClusterMemberMetadata tag = (AprilTagClusterMemberMetadata) member;
                    index++;
                    // The RED/BLUE prefix is what the alliance rule reads. A member's
                    // tagsize is stored in the cluster's own distance unit (that is how
                    // the SDK's cluster pose solve reads it), so carry that unit over
                    // instead of assuming inches: ranges stay correct for any library.
                    builder.addTag(
                            new AprilTagMetadata(
                                    tag.id, cluster.name + " " + index,
                                    tag.tagsize,
                                    cluster.distanceUnit == null
                                            ? DistanceUnit.INCH : cluster.distanceUnit
                            )
                    );
                }
            }
        } catch (Throwable e) {
            // Fall back to the stock library rather than to tags with no pose.
            builder = new AprilTagLibrary.Builder();
            builder.addLibrary(gameLibrary);
        }
        return builder.build();
    }

    /**
     * The member tags of a cluster. The list itself is not public API, so it is
     * read by reflection: the {@code clusterMembers} field first, then any
     * list-typed field, so a renamed private field in a future SDK does not
     * silently fall back to whole-cell clusters (which have no corners and no
     * per-tag ids to show). Empty when nothing readable is found.
     */
    static java.util.List<?> clusterMembersOf(AprilTagClusterMetadata cluster) {
        if (cluster == null) {
            return java.util.Collections.emptyList();
        }
        try {
            Field members = AprilTagClusterMetadata.class.getDeclaredField("clusterMembers");
            members.setAccessible(true);
            Object list = members.get(cluster);
            if (list instanceof java.util.List) {
                return (java.util.List<?>) list;
            }
        } catch (Throwable ignored) {
            // fall through to the field scan
        }
        for (Field f : AprilTagClusterMetadata.class.getDeclaredFields()) {
            if (!java.util.List.class.isAssignableFrom(f.getType())) {
                continue;
            }
            try {
                f.setAccessible(true);
                Object list = f.get(cluster);
                if (list instanceof java.util.List) {
                    return (java.util.List<?>) list;
                }
            } catch (Throwable ignored) {
                // keep scanning
            }
        }
        return java.util.Collections.emptyList();
    }

    /**
     * Every tag id that makes up a cluster, for showing on the dashboard and in
     * telemetry. A cluster detection itself carries no single id, so without this
     * the dashboard could only ever say the cell's name. Empty when the cluster
     * is null or its members cannot be read.
     */
    static java.util.List<Integer> clusterMemberIds(AprilTagClusterMetadata cluster) {
        java.util.List<Integer> ids = new java.util.ArrayList<>();
        if (cluster == null) {
            return ids;
        }
        try {
            java.lang.reflect.Method m = AprilTagClusterMetadata.class.getDeclaredMethod("getMemberIds");
            m.setAccessible(true);
            Object result = m.invoke(cluster);
            if (result instanceof java.util.List) {
                for (Object o : (java.util.List<?>) result) {
                    if (o instanceof Integer) {
                        ids.add((Integer) o);
                    }
                }
                return ids;
            }
        } catch (Throwable ignored) {
            // fall through to the member list
        }
        for (Object member : clusterMembersOf(cluster)) {
            if (member instanceof AprilTagClusterMemberMetadata) {
                ids.add(((AprilTagClusterMemberMetadata) member).id);
            }
        }
        return ids;
    }

    protected void rebuildPortal() {
        if (flipProcessor == null) {
            flipProcessor = new UpsideDownFlipProcessor(config);
        }
        if (frameGrabber == null) {
            frameGrabber = new MjpegFrameGrabber();
        }
        frameGrabber.setServer(server);
        if (portal != null) {
            try {
                portal.close();
            } catch (Exception ignored) {
            }
        }
        VisionPortal.Builder builder = new VisionPortal.Builder();
        if ("BACK".equalsIgnoreCase(config.cameraName) || "FRONT".equalsIgnoreCase(config.cameraName)) {
            // Built-in device camera, for an RC phone with no USB webcam.
            cameraUsedName = config.cameraName.toUpperCase(Locale.US);
            builder.setCamera(BuiltinCameraDirection.valueOf(cameraUsedName));
        } else {
            WebcamName webcam = resolveWebcam(hardwareMap, config.cameraName);
            if (webcam != null) {
                String used = webcam.getDeviceName();
                cameraUsedName = used == null || used.isEmpty() ? config.cameraName : used;
                if (!cameraUsedName.equals(config.cameraName)) {
                    // Opened a different camera than configured. Say so loudly
                    // (error card + telemetry) and adopt the real name, so the
                    // dashboard shows the truth and the next rebuild is exact.
                    lastError = "webcam '" + config.cameraName + "' is not in the Driver Station"
                            + " config; using '" + cameraUsedName + "' instead. Rename it in the"
                            + " RC config or fix the camera name box.";
                    telemetry.addLine(lastError);
                    config.cameraName = cameraUsedName;
                }
                builder.setCamera(webcam);
            } else {
                cameraUsedName = "BACK (no webcam found)";
                lastError = "no USB webcam in the Driver Station config (looked for '"
                        + config.cameraName + "'); using the BACK camera, which most Control Hubs"
                        + " do not have - this will detect nothing. Add the webcam in the RC"
                        + " config, or type its exact name in the camera name box.";
                telemetry.addLine(lastError);
                builder.setCamera(BuiltinCameraDirection.BACK);
            }
        }
        java.util.List<int[]> ladder = AprilTagConfig.streamLadder(
                config.resolution, config.streamFormat);
        if (ladderIndex < 0 || ladderIndex >= ladder.size()) {
            ladderIndex = 0;
        }
        int[] combo = ladder.get(ladderIndex);
        activeResolution = combo[0];
        activeStreamFormat = combo[1];
        resUsed = AprilTagConfig.RES_NAMES[activeResolution];
        fmtUsed = activeStreamFormat == AprilTagConfig.STREAM_MJPEG ? "MJPEG" : "YUY2";
        portalBuiltNanos = System.nanoTime();
        streamingOk = false;
        builder.setCameraResolution(new Size(
                AprilTagConfig.RES_W[activeResolution],
                AprilTagConfig.RES_H[activeResolution]));
        boolean builtinCamera = "BACK".equalsIgnoreCase(config.cameraName)
                || "FRONT".equalsIgnoreCase(config.cameraName)
                || cameraUsedName.startsWith("BACK") || cameraUsedName.startsWith("FRONT");
        if (!builtinCamera) {
            // Format is not optional on some cameras: Arducam global-shutter
            // models stream 640x480 only as MJPEG (YUY2 at that size is a black
            // screen), and MJPEG uses far less USB bandwidth at 720p. If this
            // combo never streams, checkStreamLadder() retries the next one.
            builder.setStreamFormat(activeStreamFormat == AprilTagConfig.STREAM_MJPEG
                    ? VisionPortal.StreamFormat.MJPEG : VisionPortal.StreamFormat.YUY2);
        }
        portal = builder.enableLiveView(config.liveView)
                // The flip goes first: VisionPortal passes one frame through the
                // processors in order, so rotating it here means detection, the
                // grabber's boxes and the Driver Station preview all see the same
                // upright image. The grabber still goes before the AprilTag
                // processor so it encodes the frame as-is, not one the AprilTag
                // processor has already converted in place.
                .addProcessor(flipProcessor).addProcessor(frameGrabber).addProcessor(aprilTag).build();

        lastResolution = config.resolution;
        lastStreamFormat = config.streamFormat;
        lastCameraName = config.cameraName;
        lastFocusApplied = "";
        lastFocusLengthApplied = Double.NaN;
        lastLiveView = config.liveView;
        pendingCameraApply = true;
        lastExposureApplied = Long.MIN_VALUE;
        lastGainApplied = Integer.MIN_VALUE;
        cameraControlsProbed = false;
    }

    private void startLimelight() {
        try {
            limelight = hardwareMap.get(Limelight3A.class, config.limelightName);
            lastPollHzApplied = config.limelightPollHz;
            limelight.setPollRateHz(lastPollHzApplied);
            limelight.start();
            lastPipelineApplied = Integer.MIN_VALUE;
            String where = limelight.getConnectionInfo();
            telemetry.addLine(
                    "Limelight: " + config.limelightName
                            + (where == null || where.isEmpty() ? "" : " @ " + where)
            );
        } catch (Exception e) {
            limelight = null;
            lastError = "limelight '" + config.limelightName + "' not found (" + e + ")";
            telemetry.addLine(lastError);
        }
    }

    /**
     * Settings the Limelight owns (poll rate for now) are pushed from the loop
     * thread.
     */
    private void applyLimelightSettings() {
        if (limelight == null) {
            return;
        }
        if (config.limelightPollHz != lastPollHzApplied) {
            lastPollHzApplied = config.limelightPollHz;
            limelight.setPollRateHz(lastPollHzApplied);
        }
    }

    /**
     * Re-sends the chosen pipeline when the choice changes or the camera reports a
     * different one; a Limelight returns to its default slot after a restart. At
     * most one send per second, and -1 leaves the camera alone.
     */
    private void keepLimelightPipeline() {
        int want = config.limelightPipeline;
        if (limelight == null || !config.isLimelight() || want < 0) {
            return;
        }
        long now = System.nanoTime();
        boolean changed = want != lastPipelineApplied;
        LLResult r = lastLLResult;
        boolean drifted = r != null && r.isValid() && r.getPipelineIndex() != want
                && now - lastPipelineSwitchNanos >= PIPELINE_RETRY_NANOS;
        if (!changed && !drifted) {
            return;
        }
        lastPipelineApplied = want;
        lastPipelineSwitchNanos = now;
        try {
            if (!limelight.pipelineSwitch(want)) {
                lastError = "Limelight refused pipeline " + want;
            }
        } catch (Exception e) {
            lastError = describeFailure("pipeline", e);
        }
    }

    /**
     * The dashboard's "push tag size" button: reads the pipeline file, rewrites
     * only the tag size to match {@code config.tagSizeIn}, and uploads it again.
     * Each refusal is a sentence the dashboard can show. If the file does not give
     * a confident answer, nothing is written.
     */
    protected void syncTagSizeToLimelight() {
        try {
            if (limelight == null || !config.isLimelight()) {
                llSync = "not in Limelight mode";
                return;
            }
            if (!limelight.isConnected()) {
                llSync = "the Limelight is not responding";
                return;
            }
            LLStatus status = limelight.getStatus();
            int slot = status == null ? -1 : status.getPipelineIndex();
            String type = status == null ? null : status.getPipelineType();
            if (slot < 0) {
                llSync = "no pipeline status from the Limelight";
                return;
            }
            if (type != null && !type.isEmpty() && !"pipe_fiducial".equals(type)) {
                llSync = "pipeline " + slot + " is " + type + ", not AprilTag - select an "
                        + "AprilTag pipeline in the Limelight UI first";
                return;
            }
            String base = llRestBase();
            if (base == null) {
                llSync = "no address for the Limelight's REST API";
                return;
            }
            String url = base + "/pipeline-atindex?index=" + slot;
            String json = httpGetJson(url);
            if (json == null) {
                llSync = "no response from " + url;
                return;
            }
            LimelightBridge.PipelinePatch patch = LimelightBridge.patchTagSize(json, config.tagSizeIn);
            if (patch.json == null) {
                llSync = "pipeline " + slot + ": " + patch.message;
                return;
            }
            if (!uploadPipelineJson(patch.json, slot)) {
                llSync = "pipeline " + slot + ": the Limelight rejected the upload";
                return;
            }
            try {
                limelight.reloadPipeline();
            } catch (Exception ignored) {
                // The file is saved either way. The next pipeline load picks it up.
            }
            llSync = "pipeline " + slot + ": " + patch.message + " - uploaded";
        } catch (Exception e) {
            llSync = "sync failed: " + e;
        }
    }

    /**
     * Base URL for REST calls. A host typed on the dashboard wins, for a camera
     * renamed away from limelight.local. Otherwise it is read from the SDK's own
     * field so REST calls reach the same host as the driver connection, falling
     * back to {@code getConnectionInfo()} (for example
     * {@code "usbnic0:172.29.1.1"}) if reflection is denied.
     */
    protected String llRestBase() {
        String host = config == null ? null : config.limelightHost;
        if (host != null && !host.isEmpty()) {
            return "http://" + host + ":5807";
        }
        if (limelight == null) {
            return null;
        }
        try {
            Field f = Limelight3A.class.getDeclaredField("baseUrl");
            f.setAccessible(true);
            Object v = f.get(limelight);
            if (v instanceof String && !((String) v).isEmpty()) {
                return (String) v;
            }
        } catch (Throwable ignored) {
            // fall through to the connection info
        }
        String info = limelightIp();
        if (info == null || info.isEmpty()) {
            return null;
        }
        Matcher ip = Pattern.compile("\\d{1,3}(\\.\\d{1,3}){3}").matcher(info);
        if (ip.find()) {
            return "http://" + ip.group() + ":5807";
        }
        if (info.indexOf(':') < 0 && info.indexOf('/') < 0) {
            return "http://" + info + ":5807"; // a bare hostname, e.g. limelight.local
        }
        return null;
    }

    /** Split out so tests can stub the network. */
    protected String httpGetJson(String url) throws IOException {
        HttpURLConnection conn = (HttpURLConnection) new URL(url).openConnection();
        try {
            conn.setRequestMethod("GET");
            conn.setConnectTimeout(1000);
            conn.setReadTimeout(1500);
            if (conn.getResponseCode() != 200) {
                return null;
            }
            try (InputStream in = conn.getInputStream()) {
                ByteArrayOutputStream buf = new ByteArrayOutputStream(16 * 1024);
                byte[] chunk = new byte[8192];
                int n;
                while ((n = in.read(chunk)) != -1 && buf.size() < 256 * 1024) {
                    buf.write(chunk, 0, n);
                }
                return new String(buf.toByteArray(), java.nio.charset.StandardCharsets.UTF_8);
            }
        } finally {
            conn.disconnect();
        }
    }

    /** Split out so tests can stub the network. */
    protected boolean uploadPipelineJson(String json, int slot) {
        return limelight != null && limelight.uploadPipeline(json, slot);
    }

    /**
     * Teardown and setup both happen on the loop thread, as with the webcam's
     * portal rebuild, so the two sources never run at the same time.
     */
    private void switchSource() {
        String from = lastCameraMode;
        String to = AprilTagConfig.normalizeMode(config.cameraMode);
        config.cameraMode = to;
        lastCameraMode = to;

        if (AprilTagConfig.MODE_LIMELIGHT.equals(to)) {
            if (portal != null) {
                try {
                    portal.close();
                } catch (Exception ignored) {
                }
                portal = null;
            }
            startLimelight();
        } else {
            if (limelight != null) {
                try {
                    limelight.stop();
                } catch (Exception ignored) {
                }
                try {
                    limelight.close();
                } catch (Exception ignored) {
                }
                limelight = null;
            }
            if (aprilTag == null) {
                aprilTag = createProcessor();
            }
            ladderIndex = 0;
            ladderExhausted = false;
            rebuildPortal();
        }
        lastError = "";
        telemetry.addLine("source " + from + " -> " + to);
    }

    private String camStateText() {
        if (config != null && config.isLimelight()) {
            if (limelight == null) {
                return "LIMELIGHT:MISSING";
            }
            if (!limelight.isConnected()) {
                return "LIMELIGHT:OFFLINE";
            }
            long staleMs = limelight.getTimeSinceLastUpdate();
            return staleMs > 2000 ? "LIMELIGHT:STALE" : "LIMELIGHT:OK";
        }
        return portal == null ? "CLOSED" : portal.getCameraState().name();
    }

    private double currentFps() {
        if (config != null && config.isLimelight()) {
            if (limelight == null || !limelight.isConnected()) {
                return 0;
            }
            LLStatus status = limelight.getStatus();
            return status == null ? 0 : status.getFps();
        }
        return portal == null ? 0 : portal.getFps();
    }

    private void applyToVision() {
        if (aprilTag != null) {
            aprilTag.setDecimation(
                    Math.max(
                            AprilTagConfig.DECIMATION_MIN,
                            Math.min(AprilTagConfig.DECIMATION_MAX, config.decimation)
                    )
            );
            try {
                AprilTagProcessor.PoseSolver solver = AprilTagProcessor.PoseSolver.valueOf(config.poseSolver);
                if (solver == AprilTagProcessor.PoseSolver.APRILTAG_BUILTIN) {
                    solver = AprilTagProcessor.PoseSolver.OPENCV_ITERATIVE;
                }
                aprilTag.setPoseSolver(solver);
            } catch (Exception e) {
                lastError = "unknown pose solver: " + config.poseSolver;
                aprilTag.setPoseSolver(AprilTagProcessor.PoseSolver.OPENCV_ITERATIVE);
            }
        }

        if (portal != null
                && (config.resolution != lastResolution || config.streamFormat != lastStreamFormat
                        || !config.cameraName.equals(lastCameraName))) {
            // The user changed the camera setup: restart the retry ladder from
            // their requested combo instead of staying on a fallback.
            ladderIndex = 0;
            ladderExhausted = false;
            rebuildPortal(); // resolution / format / camera changes need a new portal
        }

        if (portal != null && config.liveView != lastLiveView) {
            if (config.liveView) {
                portal.resumeLiveView();
            } else {
                portal.stopLiveView();
            }
            lastLiveView = config.liveView;
        }

        pendingCameraApply = true;
    }

    private void applyCameraControls() {
        if (portal == null) {
            return;
        }
        try {
            applyExposure();
        } catch (Throwable e) {
            // Recorded, not marked applied: the next dashboard change retries,
            // instead of this failure masquerading as "the setting took effect".
            lastError = "exposure: " + describeFailure("exposure", e);
        }
        try {
            applyGain();
        } catch (Throwable e) {
            lastError = "gain: " + describeFailure("gain", e);
        }
        try {
            applyFocus();
        } catch (Throwable e) {
            lastError = "focus: " + describeFailure("focus", e);
        }
        updateCameraControlStatus();
    }

    /**
     * Applies the exposure setting and reads back what the camera accepted.
     *
     * <p>Auto is not one mode: many webcams refuse {@code Mode.Auto} and only
     * offer AperturePriority or ContinuousAuto (the Logitech C270/C920 expose
     * AperturePriority + Manual). The old code tried Auto only, ignored the
     * boolean the camera returned, and marked the setting applied either way -
     * which is exactly "auto exposure is on, nothing changes". Now every
     * candidate mode is tried in order, the camera's answer is checked, the
     * mode actually in effect is read back, and a refusal is a sentence on the
     * error card instead of silence.
     */
    private void applyExposure() {
        if (config.exposureUs == lastExposureApplied) {
            return;
        }
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        if (exposure == null || !safeExposureSupported(exposure)) {
            expSupported = false;
            expModesSupported = "";
            expModeActual = "";
            lastError = "exposure: this camera reports no exposure control, so the exposure"
                    + " sliders cannot change the image (fixed firmware exposure).";
            lastExposureApplied = config.exposureUs;
            return;
        }
        expSupported = true;
        expModesSupported = exposureModesSupported(exposure);
        if (config.exposureUs <= 0) {
            boolean ok = false;
            ExposureControl.Mode used = null;
            for (ExposureControl.Mode mode : AUTO_EXPOSURE_MODES) {
                if (safeExposureModeSupported(exposure, mode)
                        && safeSetExposureMode(exposure, mode)) {
                    ok = true;
                    used = mode;
                    break;
                }
            }
            expModeActual = used != null ? used.name()
                    : safeName(safeGetExposureMode(exposure));
            if (!ok) {
                lastError = "auto exposure refused: camera accepts none of Auto /"
                        + " ContinuousAuto / AperturePriority / ShutterPriority (supported:"
                        + (expModesSupported.isEmpty() ? " none reported" : " " + expModesSupported)
                        + "). Manual exposure may still work.";
            }
        } else {
            long want = config.exposureUs;
            long minUs = safeMinExposure(exposure);
            long maxUs = safeMaxExposure(exposure);
            if (minUs != ExposureControl.unknownExposure
                    && maxUs != ExposureControl.unknownExposure && minUs >= 0 && maxUs > minUs) {
                want = Math.max(minUs, Math.min(maxUs, want));
            }
            boolean modeOk = safeExposureModeSupported(exposure, ExposureControl.Mode.Manual)
                    && safeSetExposureMode(exposure, ExposureControl.Mode.Manual);
            boolean setOk = modeOk && safeSetExposure(exposure, want);
            expModeActual = safeName(safeGetExposureMode(exposure));
            if (!setOk) {
                lastError = "manual exposure refused at " + want + " us (mode set ok=" + modeOk
                        + ", supported:" + (expModesSupported.isEmpty() ? " none" : " " + expModesSupported)
                        + ").";
            }
        }
        lastExposureApplied = config.exposureUs;
    }

    private void applyGain() {
        if (config.gain == lastGainApplied) {
            return;
        }
        if (config.gain < 0) {
            lastGainApplied = config.gain; // -1 means leave it alone; nothing to push
            return;
        }
        GainControl gain = portal.getCameraControl(GainControl.class);
        if (gain == null) {
            gainSupported = false;
            lastError = "gain: this camera reports no gain control.";
            lastGainApplied = config.gain;
            return;
        }
        gainSupported = true;
        int want = config.gain;
        try {
            int lo = gain.getMinGain();
            int hi = gain.getMaxGain();
            if (hi > lo) {
                want = Math.max(lo, Math.min(hi, want));
            }
        } catch (Throwable ignored) {
            // Unclamped: the camera's answer below is what counts.
        }
        boolean ok = false;
        try {
            ok = gain.setGain(want);
        } catch (Throwable e) {
            lastError = "gain: " + e;
        }
        if (!ok) {
            // Gain only takes effect with Manual exposure on UVC cameras.
            lastError = "gain refused at " + want + " - gain applies in Manual exposure mode"
                    + " only; untick auto exposure first, then set gain.";
        }
        lastGainApplied = config.gain;
    }

    /**
     * Applies the autofocus setting. CONTINUOUS tries ContinuousAuto first
     * (right for video: the camera keeps focusing), AUTO tries the one-shot
     * Auto first. A fixed-focus lens reports no supported mode at all - that
     * is said out loud (turn the lens ring) instead of leaving the user
     * hunting for an option that cannot exist in software.
     */
    private void applyFocus() {
        String wantMode = AprilTagConfig.normalizeFocusMode(config.focusMode);
        boolean lengthWanted = AprilTagConfig.FOCUS_FIXED.equals(wantMode)
                && config.focusLength >= 0;
        if (wantMode.equals(lastFocusApplied)
                && (!lengthWanted || config.focusLength == lastFocusLengthApplied)) {
            return;
        }
        FocusControl focus = portal.getCameraControl(FocusControl.class);
        if (focus == null) {
            focusSupported = false;
            focusModesSupported = "";
            focusModeActual = "";
            lastError = "focus: this camera reports no focus control (fixed-focus lens).";
            lastFocusApplied = wantMode;
            lastFocusLengthApplied = config.focusLength;
            return;
        }
        focusModesSupported = focusModesSupported(focus);
        focusSupported = !focusModesSupported.isEmpty() || safeFocusLengthSupported(focus);
        if (AprilTagConfig.FOCUS_UNCHANGED.equals(wantMode)) {
            focusModeActual = safeName(safeGetFocusMode(focus));
            lastFocusApplied = wantMode;
            lastFocusLengthApplied = config.focusLength;
            return;
        }
        FocusControl.Mode[] candidates;
        switch (wantMode) {
            case AprilTagConfig.FOCUS_AUTO:
                candidates = new FocusControl.Mode[]{FocusControl.Mode.Auto,
                        FocusControl.Mode.ContinuousAuto};
                break;
            case AprilTagConfig.FOCUS_CONTINUOUS:
                candidates = new FocusControl.Mode[]{FocusControl.Mode.ContinuousAuto,
                        FocusControl.Mode.Auto};
                break;
            case AprilTagConfig.FOCUS_FIXED:
                candidates = new FocusControl.Mode[]{FocusControl.Mode.Fixed};
                break;
            case AprilTagConfig.FOCUS_INFINITY:
                candidates = new FocusControl.Mode[]{FocusControl.Mode.Infinity};
                break;
            case AprilTagConfig.FOCUS_MACRO:
                candidates = new FocusControl.Mode[]{FocusControl.Mode.Macro};
                break;
            default:
                candidates = new FocusControl.Mode[0];
                break;
        }
        boolean ok = false;
        FocusControl.Mode used = null;
        for (FocusControl.Mode mode : candidates) {
            if (safeFocusModeSupported(focus, mode) && safeSetFocusMode(focus, mode)) {
                ok = true;
                used = mode;
                break;
            }
        }
        boolean lengthOk = true;
        if (ok && lengthWanted && safeFocusLengthSupported(focus)) {
            double want = config.focusLength;
            double lo = safeMinFocus(focus);
            double hi = safeMaxFocus(focus);
            if (!Double.isNaN(lo) && !Double.isNaN(hi) && hi > lo) {
                want = Math.max(lo, Math.min(hi, want));
            }
            lengthOk = safeSetFocusLength(focus, want);
        }
        focusModeActual = used != null ? used.name() : safeName(safeGetFocusMode(focus));
        if (!ok) {
            lastError = "autofocus refused for " + wantMode + ": camera accepts no matching"
                    + " focus mode (supported:"
                    + (focusModesSupported.isEmpty() ? " none - fixed-focus lens?"
                            : " " + focusModesSupported)
                    + "). Arducam OV9281 lenses are manual-focus only; turn the lens ring.";
        } else if (!lengthOk) {
            lastError = "manual focus length refused at " + config.focusLength + ".";
        }
        lastFocusApplied = wantMode;
        lastFocusLengthApplied = config.focusLength;
    }

    /** One-time read-back of everything the camera says it supports. */
    private void probeCameraControls() {
        try {
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            if (exposure != null) {
                expSupported = safeExposureSupported(exposure);
                if (expSupported) {
                    cachedExpMin = safeMinExposure(exposure);
                    cachedExpMax = safeMaxExposure(exposure);
                    expModesSupported = exposureModesSupported(exposure);
                    expModeActual = safeName(safeGetExposureMode(exposure));
                    long cur = safeGetExposure(exposure);
                    expActualUs = cur == ExposureControl.unknownExposure ? -1 : cur;
                }
            }
        } catch (Throwable ignored) {
            // Sliders keep their defaults.
        }
        try {
            GainControl gain = portal.getCameraControl(GainControl.class);
            if (gain != null) {
                gainSupported = true;
                cachedGainMin = gain.getMinGain();
                cachedGainMax = gain.getMaxGain();
            }
        } catch (Throwable ignored) {
            // Sliders keep their defaults.
        }
        try {
            FocusControl focus = portal.getCameraControl(FocusControl.class);
            if (focus != null) {
                focusModesSupported = focusModesSupported(focus);
                focusSupported = !focusModesSupported.isEmpty()
                        || safeFocusLengthSupported(focus);
                if (focusSupported) {
                    cachedFocusMin = safeMinFocus(focus);
                    cachedFocusMax = safeMaxFocus(focus);
                    focusModeActual = safeName(safeGetFocusMode(focus));
                    focusActual = safeGetFocus(focus);
                }
            }
        } catch (Throwable ignored) {
            // The dashboard keeps its default slider range.
        }
        updateCameraControlStatus();
    }

    /** The one line that tells the user what the camera actually accepted. */
    private void updateCameraControlStatus() {
        if (portal == null || config.isLimelight()) {
            cameraControlStatus = "";
            return;
        }
        StringBuilder sb = new StringBuilder("camera controls: exposure ");
        if (expSupported) {
            sb.append(expModesSupported.isEmpty() ? "supported" : "[" + expModesSupported + "]");
            sb.append(" now ").append(expModeActual.isEmpty() ? "?" : expModeActual);
        } else {
            sb.append("NOT supported by this camera");
        }
        sb.append(" / focus ");
        if (focusSupported) {
            sb.append(focusModesSupported.isEmpty() ? "length only" : "[" + focusModesSupported + "]");
            sb.append(" now ").append(focusModeActual.isEmpty() ? "?" : focusModeActual);
        } else {
            sb.append("NOT supported (fixed-focus lens?)");
        }
        sb.append(" / gain ").append(gainSupported ? "supported" : "NOT supported");
        cameraControlStatus = sb.toString();
    }

    private static String safeName(Enum<?> mode) {
        return mode == null ? "" : mode.name();
    }

    private static String exposureModesSupported(ExposureControl e) {
        StringBuilder sb = new StringBuilder();
        for (ExposureControl.Mode m : ExposureControl.Mode.values()) {
            if (m != ExposureControl.Mode.Unknown && safeExposureModeSupported(e, m)) {
                if (sb.length() > 0) sb.append(',');
                sb.append(m.name());
            }
        }
        return sb.toString();
    }

    private static String focusModesSupported(FocusControl f) {
        StringBuilder sb = new StringBuilder();
        for (FocusControl.Mode m : FocusControl.Mode.values()) {
            if (m != FocusControl.Mode.Unknown && safeFocusModeSupported(f, m)) {
                if (sb.length() > 0) sb.append(',');
                sb.append(m.name());
            }
        }
        return sb.toString();
    }

    private static boolean safeExposureSupported(ExposureControl e) {
        try { return e.isExposureSupported(); } catch (Throwable t) { return false; }
    }

    private static boolean safeExposureModeSupported(ExposureControl e, ExposureControl.Mode m) {
        try { return e.isModeSupported(m); } catch (Throwable t) { return false; }
    }

    private static boolean safeSetExposureMode(ExposureControl e, ExposureControl.Mode m) {
        try { return e.setMode(m); } catch (Throwable t) { return false; }
    }

    private static ExposureControl.Mode safeGetExposureMode(ExposureControl e) {
        try { return e.getMode(); } catch (Throwable t) { return null; }
    }

    private static long safeMinExposure(ExposureControl e) {
        try { return e.getMinExposure(TimeUnit.MICROSECONDS); }
        catch (Throwable t) { return ExposureControl.unknownExposure; }
    }

    private static long safeMaxExposure(ExposureControl e) {
        try { return e.getMaxExposure(TimeUnit.MICROSECONDS); }
        catch (Throwable t) { return ExposureControl.unknownExposure; }
    }

    private static long safeGetExposure(ExposureControl e) {
        try { return e.getExposure(TimeUnit.MICROSECONDS); }
        catch (Throwable t) { return ExposureControl.unknownExposure; }
    }

    private static boolean safeSetExposure(ExposureControl e, long us) {
        try { return e.setExposure(us, TimeUnit.MICROSECONDS); } catch (Throwable t) { return false; }
    }

    private static boolean safeFocusModeSupported(FocusControl f, FocusControl.Mode m) {
        try { return f.isModeSupported(m); } catch (Throwable t) { return false; }
    }

    private static boolean safeSetFocusMode(FocusControl f, FocusControl.Mode m) {
        try { return f.setMode(m); } catch (Throwable t) { return false; }
    }

    private static FocusControl.Mode safeGetFocusMode(FocusControl f) {
        try { return f.getMode(); } catch (Throwable t) { return null; }
    }

    private static boolean safeFocusLengthSupported(FocusControl f) {
        try { return f.isFocusLengthSupported(); } catch (Throwable t) { return false; }
    }

    private static double safeMinFocus(FocusControl f) {
        try { return f.getMinFocusLength(); } catch (Throwable t) { return Double.NaN; }
    }

    private static double safeMaxFocus(FocusControl f) {
        try { return f.getMaxFocusLength(); } catch (Throwable t) { return Double.NaN; }
    }

    private static double safeGetFocus(FocusControl f) {
        try { return f.getFocusLength(); } catch (Throwable t) { return Double.NaN; }
    }

    private static boolean safeSetFocusLength(FocusControl f, double len) {
        try { return f.setFocusLength(len); } catch (Throwable t) { return false; }
    }

    /**
     * If a freshly built portal never reaches STREAMING with frames, rebuild
     * it with the next resolution/format from the ladder. This is the
     * Arducam black-screen fix: 640x480 YUY2 simply does not exist on those
     * cameras, so the portal sits in ERROR/CLOSED forever unless something
     * retries MJPEG. A portal that streamed once is never rebuilt by this.
     */
    private void checkStreamLadder() {
        if (portal == null || config.isLimelight() || ladderExhausted) {
            return;
        }
        long now = System.nanoTime();
        if (portalBuiltNanos != 0 && now - portalBuiltNanos < STREAM_RETRY_NANOS) {
            return; // still opening / starting the stream
        }
        boolean streaming = false;
        double fps = 0;
        try {
            streaming = portal.getCameraState() == VisionPortal.CameraState.STREAMING;
            fps = portal.getFps();
        } catch (Throwable e) {
            lastError = describeFailure("stream check", e);
            return;
        }
        if (streaming && fps > 0.5) {
            streamingOk = true;
            return;
        }
        if (streamingOk) {
            return; // was streaming; a hiccup is not a reason to rebuild
        }
        java.util.List<int[]> ladder = AprilTagConfig.streamLadder(
                config.resolution, config.streamFormat);
        if (ladderIndex + 1 < ladder.size()) {
            int triedRes = activeResolution;
            int triedFmt = activeStreamFormat;
            ladderIndex++;
            int[] next = ladder.get(ladderIndex);
            lastError = "camera did not stream at " + resName(triedRes) + " " + fmtName(triedFmt)
                    + " (cam=" + camStateText() + ") - retrying " + resName(next[0]) + " "
                    + fmtName(next[1]) + ". Some cameras (Arducam global shutter) only"
                    + " stream certain resolutions in MJPEG, not YUY2.";
            telemetry.addLine(lastError);
            rebuildPortal();
        } else {
            ladderExhausted = true;
            lastError = "camera never streamed at any tried resolution/format: "
                    + ladderDescription(ladder) + " (cam=" + camStateText() + "). Check the"
                    + " device chip / RC camera name, the USB cable or port (Arducam may"
                    + " need a powered hub), and that the lens cap is off.";
            telemetry.addLine(lastError);
        }
    }

    private static String resName(int resIndex) {
        return resIndex >= 0 && resIndex < AprilTagConfig.RES_NAMES.length
                ? AprilTagConfig.RES_NAMES[resIndex] : "?";
    }

    private static String fmtName(int fmt) {
        return fmt == AprilTagConfig.STREAM_MJPEG ? "MJPEG" : "YUY2";
    }

    private static String ladderDescription(java.util.List<int[]> ladder) {
        StringBuilder sb = new StringBuilder();
        for (int[] c : ladder) {
            if (sb.length() > 0) sb.append(", ");
            sb.append(resName(c[0])).append(' ').append(fmtName(c[1]));
        }
        return sb.toString();
    }

    private String limelightIp() {
        if (limelight == null) {
            return null;
        }
        try {
            return limelight.getConnectionInfo();
        } catch (Exception e) {
            return null;
        }
    }

    /**
     * Read from the result the loop already fetched; {@code getStatus()} would be
     * an extra HTTP call.
     */
    private String llPipeText() {
        LLResult r = lastLLResult;
        if (r == null || !r.isValid()) {
            return "";
        }
        String type = r.getPipelineType();
        return r.getPipelineIndex() + "/" + (type == null || type.isEmpty() ? "?" : type);
    }

    private String streamUrl() {
        return "/stream.mjpg";
    }

    /**
     * The Limelight's MJPEG feed on port 5802, which has no pipeline overlay.
     * Derived from the REST address, so a host typed on the dashboard moves the
     * video with it. Empty when there is none.
     */
    protected String llStreamUrl() {
        String rest = llRestBase(); // http://<host>:5807
        if (rest == null) {
            return "";
        }
        int scheme = rest.indexOf("//");
        int port = rest.lastIndexOf(':');
        if (port <= scheme) {
            return "";
        }
        return rest.substring(0, port) + ":5802/";
    }

    /**
     * Webcam frames are published by {@link MjpegFrameGrabber}. The Limelight's
     * feed is relayed by the server, opened once and only while a page is watching.
     */
    private void updateStreamRelay() {
        if (server == null) {
            return;
        }
        server.setRelayUrl(config != null && config.isLimelight() ? llStreamUrl() : "");
    }

    private String buildStateJson() {
        StringBuilder sb = new StringBuilder(4096);
        sb.append('{');
        AprilTagConfig.field(sb, "camState", camStateText()).append(',');
        AprilTagConfig.field(sb, "cameraUsed", cameraUsedName).append(',');
        AprilTagConfig.field(sb, "fps", currentFps(), 1).append(',');
        AprilTagConfig.field(sb, "loopMs", (double) loopMs).append(',');
        AprilTagConfig.field(sb, "ip", AprilTagDashboardServer.firstLanIp()).append(',');
        // Lets the dashboard link to the Limelight's own page (port 5801).
        AprilTagConfig.field(sb, "llIp", limelightIp()).append(',');
        // The "push tag size" button's outcome, and the pipeline the device is running.
        AprilTagConfig.field(sb, "llSync", llSync).append(',');
        AprilTagConfig.field(sb, "llPipe", llPipeText()).append(',');
        AprilTagConfig.field(sb, "error", lastError).append(',');
        // Same origin as the page, so the stream works over wifi and through adb
        // reverse.
        AprilTagConfig.field(sb, "streamUrl", streamUrl()).append(',');

        // Live camera control ranges, so the dashboard sliders can adapt to the webcam.
        // Probed once when streaming starts, to avoid querying the USB camera on every
        // frame.
        if (!cameraControlsProbed && portal != null
                && portal.getCameraState() == VisionPortal.CameraState.STREAMING) {
            probeCameraControls();
            cameraControlsProbed = true;
        }
        AprilTagConfig.field(sb, "expMinUs", (double) cachedExpMin).append(',');
        AprilTagConfig.field(sb, "expMaxUs", (double) cachedExpMax).append(',');
        AprilTagConfig.field(sb, "gainMin", cachedGainMin).append(',');
        AprilTagConfig.field(sb, "gainMax", cachedGainMax).append(',');
        AprilTagConfig.field(sb, "expSupported", expSupported).append(',');
        AprilTagConfig.field(sb, "expModes", expModesSupported).append(',');
        AprilTagConfig.field(sb, "expModeActual", expModeActual).append(',');
        AprilTagConfig.field(sb, "expActualUs", (double) expActualUs).append(',');
        AprilTagConfig.field(sb, "focusSupported", focusSupported).append(',');
        AprilTagConfig.field(sb, "focusModes", focusModesSupported).append(',');
        AprilTagConfig.field(sb, "focusModeActual", focusModeActual).append(',');
        AprilTagConfig.field(sb, "focusMin", cachedFocusMin, 3).append(',');
        AprilTagConfig.field(sb, "focusMax", cachedFocusMax, 3).append(',');
        AprilTagConfig.field(sb, "resUsed", resUsed).append(',');
        AprilTagConfig.field(sb, "fmtUsed", fmtUsed).append(',');
        AprilTagConfig.field(sb, "camCtlStatus", cameraControlStatus).append(',');

        sb.append("\"config\":").append(config.toJson()).append(',');

        AprilTagDetection target = null;
        String targetWhy = "";
        try {
            target = AprilTagTargeting.bestTarget(latestDetections, config);
            if (target == null) {
                targetWhy = AprilTagTargeting.noTargetReason(latestDetections, config);
            }
        } catch (Throwable e) {
            // Targeting depends on SDK detection classes. Keep serving the page if they are
            // missing.
            lastError = describeFailure("targeting", e);
            target = null;
            targetWhy = "targeting failed - " + e;
        }
        if (target == null) {
            sb.append("\"target\":null,");
        } else {
            sb.append("\"target\":");
            appendDetection(sb, target);
            sb.append(',');
        }
        AprilTagConfig.field(sb, "targetWhy", targetWhy).append(',');

        // Hive cell tip check (see AprilTagConfig.isTipped). Uses the nearest cell
        // whether or not
        // it is scorable: a tipped cell is one whose tags are not scorable, so limiting
        // this to
        // scorable targets would hide the case it exists to report.
        AprilTagDetection nearest = null;
        for (AprilTagDetection d : latestDetections) {
            if (d.ftcPose != null
                    && (nearest == null || d.ftcPose.range < nearest.ftcPose.range)) {
                nearest = d;
            }
        }
        double hivePitch = nearest == null ? Double.NaN : nearest.ftcPose.pitch;
        boolean isTipped = AprilTagConfig.isTipped(
                hivePitch, config.hiveBaselinePitchDeg,
                config.hiveTippedThresholdDeg
        );
        sb.append("\"hive\":{");
        AprilTagConfig.field(sb, "isTipped", isTipped).append(',');
        AprilTagConfig.field(sb, "pitch", hivePitch, 1).append(',');
        AprilTagConfig.field(sb, "baselinePitchDeg", config.hiveBaselinePitchDeg, 1).append(',');
        AprilTagConfig.field(sb, "thresholdDeg", config.hiveTippedThresholdDeg, 1).append(',');
        AprilTagConfig.field(sb, "visible", nearest != null);
        sb.append("},");

        // Every tag in view is listed, whether or not it passes the targeting
        // rules: the scorable flag on each row is what marks the ones that pass,
        // and hiding the rest made "no tags" and "tags, but none scorable"
        // indistinguishable on the page.
        sb.append("\"detections\":[");
        boolean first = true;
        for (AprilTagDetection d : latestDetections) {
            if (!first) {
                sb.append(',');
            }
            first = false;
            appendDetection(sb, d);
        }
        sb.append("]}");
        return sb.toString();
    }

    /**
     * A tag that cannot be described (a class missing from the running SDK, say)
     * still gets a valid row, because a broken array would take the page down.
     */
    private void appendDetection(StringBuilder sb, AprilTagDetection d) {
        StringBuilder one = new StringBuilder(256);
        try {
            appendDetectionFields(one, d);
            sb.append(one);
        } catch (Throwable e) {
            lastError = describeFailure("detection", e);
            sb.append("{\"kind\":\"single\",\"name\":null,\"id\":-1,\"ids\":[],\"meta\":false,").append(
                    "\"scorable\":false,\"percent\":0,\"margin\":0,\"hamming\":0,"
            ).append("\"hasPose\":false,\"range\":null,\"bearing\":null,\"elevation\":null,").append(
                    "\"x\":null,\"y\":null,\"z\":null,\"pitch\":null,\"roll\":null,"
            ).append("\"yaw\":null}");
        }
    }

    private void appendDetectionFields(StringBuilder sb, AprilTagDetection d) {
        boolean cluster = d instanceof AprilTagClusterDetection;
        boolean single = d instanceof AprilTagSingleDetection;
        String name = null;
        int id = -1;
        int percent = 0;
        boolean meta = false;
        float margin = 0;
        int hamming = 0;

        if (cluster) {
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            percent = c.percentClusterFound;
            meta = c.metadata != null;
            name = meta ? c.metadata.name : null;
        } else if (single) {
            AprilTagSingleDetection s = (AprilTagSingleDetection) d;
            id = s.id;
            margin = s.decisionMargin;
            hamming = s.hamming;
            meta = s.metadata != null;
            name = meta ? s.metadata.name : null;
        }

        sb.append('{');
        // "kind" is the string the page (and the desktop sim) switch on. It used
        // to be a boolean, which made every cluster render as a margin-0 single.
        AprilTagConfig.field(sb, "kind", cluster ? "cluster" : "single").append(',');
        if (name == null) {
            sb.append("\"name\":null,");
        } else {
            AprilTagConfig.field(sb, "name", name).append(',');
        }
        AprilTagConfig.field(sb, "id", id).append(',');
        // Every tag id behind this detection: the tag's own id for a single, all
        // member ids for a cluster (which has no id of its own).
        sb.append("\"ids\":[");
        boolean firstId = true;
        if (single) {
            sb.append(id);
        } else if (cluster) {
            for (Integer memberId : clusterMemberIds(
                    ((AprilTagClusterDetection) d).metadata)) {
                if (!firstId) {
                    sb.append(',');
                }
                firstId = false;
                sb.append(memberId);
            }
        }
        sb.append("],");
        AprilTagConfig.field(sb, "meta", meta).append(',');
        AprilTagConfig.field(sb, "scorable", AprilTagTargeting.isScorable(d, config)).append(',');
        AprilTagConfig.field(sb, "percent", percent).append(',');
        AprilTagConfig.field(sb, "margin", margin, 1).append(',');
        AprilTagConfig.field(sb, "hamming", hamming).append(',');
        // A detection can have no solved pose (no solver, a failed solve, or a tag the
        // SDK could not
        // localise). Sending nulls keeps the tag on the dashboard instead of throwing
        // from the
        // state builder.
        AprilTagConfig.field(sb, "hasPose", d.ftcPose != null).append(',');
        AprilTagConfig.field(sb, "range", d.ftcPose == null ? Double.NaN : d.ftcPose.range, 1).append(',');
        AprilTagConfig.field(sb, "bearing", d.ftcPose == null ? Double.NaN : d.ftcPose.bearing, 1).append(',');
        AprilTagConfig.field(sb, "elevation", d.ftcPose == null ? Double.NaN : d.ftcPose.elevation, 1).append(',');
        AprilTagConfig.field(sb, "x", d.ftcPose == null ? Double.NaN : d.ftcPose.x, 1).append(',');
        AprilTagConfig.field(sb, "y", d.ftcPose == null ? Double.NaN : d.ftcPose.y, 1).append(',');
        AprilTagConfig.field(sb, "z", d.ftcPose == null ? Double.NaN : d.ftcPose.z, 1).append(',');
        AprilTagConfig.field(sb, "pitch", d.ftcPose == null ? Double.NaN : d.ftcPose.pitch, 1).append(',');
        AprilTagConfig.field(sb, "roll", d.ftcPose == null ? Double.NaN : d.ftcPose.roll, 1).append(',');
        AprilTagConfig.field(sb, "yaw", d.ftcPose == null ? Double.NaN : d.ftcPose.yaw, 1);
        sb.append('}');
    }

    private static String describe(AprilTagDetection d) {
        if (d instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            return String.format(
                    Locale.US, "cluster %s IDs %s  %d%% visible  roll %.0f deg  range %.1f in",
                    c.metadata == null ? "?" : c.metadata.name,
                    clusterMemberIds(c.metadata),
                    c.percentClusterFound,
                    c.ftcPose == null ? Double.NaN : c.ftcPose.roll,
                    c.ftcPose == null ? Double.NaN : c.ftcPose.range
            );
        }
        if (d instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection s = (AprilTagSingleDetection) d;
            return String.format(
                    Locale.US, "single ID %d (%s)  margin %.0f  range %.1f in",
                    s.id, s.metadata == null ? "no metadata" : s.metadata.name,
                    s.decisionMargin,
                    s.ftcPose == null ? Double.NaN : s.ftcPose.range
            );
        }
        return "unknown detection type";
    }
}