class WorkerClient {
  constructor() {
    this.worker = new Worker("/detector.worker.js", { type: "module" });
    this.pending = null;
    this.worker.onmessage = ({ data }) => {
      if (!this.pending) return;
      const { resolve, reject, timer } = this.pending;
      clearTimeout(timer);
      this.pending = null;
      data.type === "error" ? reject(new Error(data.error)) : resolve(data);
    };
    this.worker.onerror = (event) =>
      this.fail(new Error(event.message || "识别线程初始化失败"));
  }
  fail(error) {
    if (this.pending) {
      clearTimeout(this.pending.timer);
      this.pending.reject(error);
      this.pending = null;
    }
  }
  ask(message, transfer = []) {
    if (this.pending) return Promise.reject(new Error("识别帧仍在处理中"));
    return new Promise((resolve, reject) => {
      const timer = setTimeout(
        () => this.fail(new Error("识别线程响应超时，请重新开始")),
        45000,
      );
      this.pending = { resolve, reject, timer };
      this.worker.postMessage(message, transfer);
    });
  }
  close() {
    this.fail(new Error("识别已停止"));
    this.worker.terminate();
  }
}


// Compare under the actual page load. The two engines never infer concurrently.
// Retain the original bitmap during the short CPU trial so a failed trial or a
// wrong-hand result can immediately fall back to the GPU on that same frame.
export class DetectorClient {
  constructor({makeWorker = () => new WorkerClient(), copy = bitmap => createImageBitmap(bitmap)} = {}) {
    this.makeWorker = makeWorker;
    this.copy = copy;
    this.live = makeWorker();
    this.samples = [];
    this.handFrames = 0;
    this.cpuSamples = [];
  }
  selected(result) {
    return result?.handedness?.some(h => h[0]?.categoryName === this.options.expected);
  }
  async ask(message, transfer = []) {
    if (message.type === "init") {
      this.options = message;
      const ready = await this.live.ask(message);
      this.compare = message.webcam && ready.delegate === "GPU";
      return ready;
    }
    const started = performance.now();
    if (this.probeReady) {
      const trial = this.trial;
      let copy;
      try {
        copy = await this.copy(message.bitmap);
        if (this.closed) throw Error("识别已停止");
        const response = await trial.ask({...message, bitmap:copy}, [copy]);
        if (this.selected(response.result)) {
          message.bitmap.close();
          this.cpuSamples.push(Math.max(response.inference_ms, performance.now()-started));
          if (this.cpuSamples.length === 9) {
            // Ignore two cold frames. Retain the GPU unless CPU clearly wins.
            const cpu = this.cpuSamples.slice(2).sort((a,b)=>a-b)[3];
            if (cpu < this.gpuMedian * .9) {
              this.live.close();
              this.live = trial;
              this.trial = null;
              this.probeReady = false;
              response.delegateChange = {delegate:"CPU",gpu_ms:this.gpuMedian,cpu_ms:cpu};
            } else this.dropTrial();
          }
          return response;
        }
      } catch (error) {
        if (this.closed) { message.bitmap.close(); throw error; }
      } finally { copy?.close(); }
      this.dropTrial();
    }
    const response = await this.live.ask(message, transfer);
    if (this.compare && !this.closed && this.selected(response.result)) {
      // Ignore shader compilation and initial scene setup when comparing backends.
      if (++this.handFrames <= 12) return response;
      this.samples.push(Math.max(response.inference_ms, performance.now()-started));
      if (this.samples.length > 9) this.samples.shift();
      if (this.samples.length === 9) {
        this.gpuMedian = [...this.samples].sort((a,b)=>a-b)[4];
        if (this.gpuMedian > Math.min(22, 1000 / (this.options.fps || 30))) {
          this.compare = false;
          try {
            const trial = this.trial = this.makeWorker();
            void trial.ask({...this.options,cpuTrial:true}).then(() => {
              if (this.trial === trial) this.probeReady = true;
            }).catch(() => this.dropTrial());
          } catch { this.dropTrial(); }
        }
      }
    }
    return response;
  }
  dropTrial() { this.probeReady = false; this.trial?.close(); this.trial = null; }
  close() { this.closed = true; this.dropTrial(); this.live.close(); }
}
