// MediaPipe runs off the UI thread. A transferred frame is always released.
import {
  HandLandmarker,
  FilesetResolver,
} from "/vendor/mediapipe/vision_bundle.mjs";

let detector;
self.onmessage = async ({ data }) => {
  try {
    if (data.type === "init") {
      // tasks-vision 1.x module workers need the ESM WASM loader (second arg).
      const fileset = await FilesetResolver.forVisionTasks(
        "/vendor/mediapipe/wasm",
        true,
      );
      let renderer = "", softwareRenderer = false;
      if (data.webcam && !data.cpuTrial) {
        // An available WebGL context can still be emulated entirely in software.
        try {
          const probe = typeof OffscreenCanvas === "undefined" ? null : new OffscreenCanvas(1, 1).getContext("webgl2", {powerPreference:"high-performance"});
          if (probe) {
            const ext = probe.getExtension("WEBGL_debug_renderer_info");
            renderer = ext ? probe.getParameter(ext.UNMASKED_RENDERER_WEBGL) : "";
            softwareRenderer = /swiftshader|llvmpipe|softpipe|software rasterizer|microsoft basic render/i.test(renderer);
            probe.getExtension("WEBGL_lose_context")?.loseContext();
          }
        } catch { /* The optional renderer query may be blocked by the browser. */ }
      }
      const numHands = data.numHands === 1 ? 1 : 2;
      const options = {
        baseOptions: {
          modelAssetPath: "/hand_landmarker.task",
          delegate: "GPU",
        },
        runningMode: "VIDEO",
        numHands,
        minHandDetectionConfidence: 0.5,
        minHandPresenceConfidence: 0.5,
        minTrackingConfidence: 0.5,
      };
      let delegate = "GPU",
        fallbackReason = null;
      try {
        if (softwareRenderer || data.cpuTrial) {
          delegate = "CPU";
          detector = await HandLandmarker.createFromOptions(fileset, {
            ...options, baseOptions: {...options.baseOptions, delegate}
          });
        } else detector = await HandLandmarker.createFromOptions(fileset, {
          ...options,
          canvas: new OffscreenCanvas(1, 1),
        });
      } catch (error) {
        if (delegate === "CPU") throw error;
        fallbackReason = String(error.message || error);
        delegate = "CPU";
        // Reload the ESM factory if a partially constructed GPU task failed.
        fileset.wasmLoaderPath += "?fallback=cpu";
        detector = await HandLandmarker.createFromOptions(fileset, {
          ...options,
          baseOptions: { ...options.baseOptions, delegate: "CPU" },
        });
      }
      self.postMessage({ type: "ready", delegate, fallbackReason, softwareRenderer, renderer, numHands });
    } else if (data.type === "frame") {
      const started = performance.now();
      try {
        const result = detector.detectForVideo(data.bitmap, data.timestamp_ms);
        self.postMessage({
          type: "result",
          result,
          inference_ms: performance.now() - started,
        });
      } finally {
        data.bitmap.close();
      }
    }
  } catch (error) {
    self.postMessage({ type: "error", error: String(error.message || error) });
  }
};
