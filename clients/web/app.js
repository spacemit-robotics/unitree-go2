/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
(() => {
  "use strict";

  const ENABLE_NETWORK_SWITCH = false;
  const applicationId = "unitree-go2-sdk";
  let applicationVerified = false;
  const conservativeLimits = [0.35, 0.25, 0.50];
  const modeLimits = {
    walk: [1.00, 0.40, 1.00],
    supermimic_rough: [0.75, 0.35, 1.00],
    // CTS comprehensive-terrain physical envelope: half of the trained
    // translation range, full trained yaw range.
    terrain: [1.00, 0.50, 2.00],
  };
  const axes = [0, 0, 0];
  const heldKeys = new Set();
  const driveKeys = new Set(["KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE"]);
  let pendingMode = null;
  let selectedMode = "terrain";
  let sending = false;
  let followPreview = false;
  let followAuto = false;
  let followReady = false;
  let cameraEnabled = false;
  let cameraPending = false;
  let cameraRevision = 0;
  let controlSource = "web";
  let selectedRobot = null;
  let localRobot = null;
  let httpSession = null;
  let robotOnline = false;
  let robotGeneration = 0;
  let switchingRobot = false;
  let robots = [];
  let listingRobots = false;
  let checkingStatus = null;
  let peer = null;
  let channel = null;
  let connecting = false;
  let lastAckAt = 0;
  let lastAckSequence = -1;
  let commandSequence = 0;
  let nextConnectAt = 0;

  const $ = (selector) => document.querySelector(selector);
  const connection = $("#connection");
  const lightToggle = $("#light-toggle");
  const cameraToggle = $("#camera-toggle");
  const cameraStream = $("#camera-stream");
  const cameraPlaceholder = $("#camera-placeholder");
  const cameraStatus = $("#camera-status");
  const landscapeButton = $("#enter-landscape");
  const rotateMessage = $("#rotate-message");
  const robotsButton = $("#robots-button");
  const robotsDialog = $("#robots-dialog");
  const robotsList = $("#robots-list");

  async function request(path, options = {}, timeout = 1800) {
    if (options.method === "POST" && !applicationVerified) throw new Error("请连接 Go2 SDK 网页");
    const controller = new AbortController();
    const timer = window.setTimeout(() => controller.abort(), timeout);
    try {
      const response = await fetch(path, {
        ...options, headers: { ...options.headers, "X-Go2-Application": applicationId }, signal: controller.signal,
      });
      // Keep the deadline active while reading the body. A dropped mobile
      // connection can deliver headers and then leave the body pending.
      const payload = await response.json();
      const identity = path === "/api/robots" || /^\/api\/robots\/[^/]+\/status$/.test(path);
      if (response.ok && identity) {
        applicationVerified = payload.application === applicationId;
        if (!applicationVerified) {
          disconnectControl();
          throw new Error("当前地址不是 Go2 SDK 网页服务");
        }
      }
      return { ok: response.ok, payload };
    } finally {
      window.clearTimeout(timer);
    }
  }

  function api(path, robot = selectedRobot) {
    return `/api/robots/${robot}/${path}`;
  }

  function controlEnabled() {
    return applicationVerified && robotOnline && !switchingRobot && controlSource !== "sbus";
  }

  function streamAlive() {
    return (httpSession !== null || channel?.readyState === "open") && performance.now() - lastAckAt < 1200;
  }

  function disconnectControl() {
    const previous = peer;
    peer = channel = httpSession = null;
    connecting = false;
    lastAckAt = 0;
    lastAckSequence = -1;
    robotOnline = false;
    axes.fill(0);
    heldKeys.clear();
    pendingMode = null;
    showAxes();
    document.querySelectorAll(".joystick").forEach((stick) => stick.dispatchEvent(new Event("go2-stick-reset")));
    previous?.close();
    updateControls();
    setConnection(false, "正在重连…");
    nextConnectAt = performance.now() + 500;
  }

  function controlAck(connected, source) {
    lastAckAt = performance.now();
    robotOnline = connected;
    if (!robotOnline || source !== controlSource) {
      axes.fill(0);
      heldKeys.clear();
      pendingMode = null;
      showAxes();
    }
    controlSource = source;
    setConnection(robotOnline);
    updateControls();
  }

  function rtcFailed() {
    disconnectControl();
    // A phone may reach the local page without a usable WebRTC route.
    // Never send joystick requests through another robot's HTTP proxy.
    if (applicationVerified && selectedRobot === localRobot && !switchingRobot && !document.hidden) {
      httpSession = { busy: false, flush: false };
      sendCommand();
    }
  }

  async function sendHttpAxes(session, force) {
    // Keep only the current position. A release during a request gets the next slot immediately.
    if (session.busy) {
      if (force) session.flush = true;
      return;
    }
    session.busy = true;
    const target = selectedRobot;
    try {
      const { ok, payload } = await request(api("command", target), {
        method: "POST", headers: { "Content-Type": "application/json", "X-Go2-Robot": target },
        body: JSON.stringify({ axes: [...axes] }),
      }, 250);
      if (session !== httpSession || switchingRobot) return;
      if (!ok || payload.robot !== target || payload.application !== applicationId ||
          typeof payload.accepted !== "boolean" || !["web", "terminal", "sbus"].includes(payload.control_source)) {
        throw new Error("控制响应无效");
      }
      drawBoxes(payload.follow);
      controlAck(payload.accepted || payload.control_source === "sbus", payload.control_source);
    } catch (_) {
      if (session === httpSession) disconnectControl();
    } finally {
      session.busy = false;
      if (session === httpSession && session.flush) {
        session.flush = false;
        sendCommand();
      }
    }
  }

  async function connectControl() {
    if (httpSession) {
      if (!streamAlive()) disconnectControl();
      return;
    }
    if (!applicationVerified || !selectedRobot || switchingRobot || connecting || document.hidden || performance.now() < nextConnectAt) return;
    if (peer) {
      if (streamAlive() || (channel?.readyState !== "open" && performance.now() - lastAckAt < 5000)) return;
      rtcFailed();
      return;
    }
    connecting = true;
    const generation = robotGeneration;
    const target = selectedRobot;
    let current, data;
    try {
      current = new RTCPeerConnection({ iceServers: [] });
      peer = current;
      data = current.createDataChannel("go2-velocity", { ordered: false, maxPacketLifeTime: 100 });
    } catch (_) {
      rtcFailed();
      return;
    }
    channel = data;
    data.onopen = () => {
      if (peer !== current) return;
      lastAckAt = performance.now();
      sendCommand(true);
    };
    data.onmessage = (event) => {
      if (peer !== current || generation !== robotGeneration) return;
      let packet;
      try { packet = JSON.parse(event.data); } catch (_) { return; }
      if (!Number.isInteger(packet.seq) || packet.seq <= lastAckSequence || packet.seq > commandSequence) return;
      lastAckSequence = packet.seq;
      drawBoxes(packet.follow);
      controlAck(Boolean(packet.connected), packet.control_source || "web");
    };
    data.onclose = data.onerror = () => { if (peer === current) rtcFailed(); };
    current.onconnectionstatechange = () => {
      if (peer === current && ["failed", "closed"].includes(current.connectionState)) rtcFailed();
    };
    try {
      await current.setLocalDescription(await current.createOffer());
      await waitForIce(current);
      if (peer !== current) return;
      const result = await request(api("rtc/offer", target), {
        method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ type: "offer", sdp: current.localDescription.sdp }),
      }, 10000);
      if (peer !== current) return;
      if (!result.ok) throw new Error(result.payload.error || "连接建立失败");
      await current.setRemoteDescription(result.payload);
      lastAckAt = performance.now();
    } catch (_) {
      if (peer === current) rtcFailed();
    } finally {
      if (peer === current) connecting = false;
    }
  }

  function waitForIce(current) {
    return new Promise((resolve, reject) => {
      if (current.iceGatheringState === "complete") return resolve();
      const timer = window.setTimeout(() => reject(new Error("连接建立超时")), 5000);
      const changed = () => {
        if (current.iceGatheringState !== "complete") return;
        window.clearTimeout(timer);
        current.removeEventListener("icegatheringstatechange", changed);
        resolve();
      };
      current.addEventListener("icegatheringstatechange", changed);
      changed();
    });
  }

  const followVideo = $("#follow-camera");
  const eisToggle = $("#follow-eis");
  const uwbToggle = $("#follow-uwb");
  function bindFollowToggle(button, path, label) {
    button.addEventListener("click", async () => {
      const robot = selectedRobot;
      button.disabled = true;
      try {
        const enabled = button.getAttribute("aria-pressed") !== "true";
        const result = await request(api(path, robot), {
          method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ enabled }),
        });
        if (!result.ok) throw new Error(result.payload.error);
        if (robot === selectedRobot) clearBoxes();
      } catch {
        if (robot === selectedRobot) cameraStatus.textContent = `切换${label}失败`;
      }
    });
  }
  bindFollowToggle(eisToggle, "follow/eis", "防抖");
  bindFollowToggle(uwbToggle, "follow/uwb", "UWB 加强");
  const overlay = $("#follow-boxes");
  const pen = overlay.getContext("2d");
  let videoSession = null;
  let previewPresented = false;
  let videoRetry = 0;
  let boxTimeout = 0;
  let lastBoxStamp = "";

  function clearBoxes() {
    window.clearTimeout(boxTimeout);
    pen.clearRect(0, 0, overlay.width, overlay.height);
  }

  function hasVideoFrame() {
    return videoSession?.frameAt > 0 && performance.now() - videoSession.frameAt < 900 &&
      !document.hidden && !followVideo.paused && followVideo.readyState >= 2;
  }

  function renderFollowVideo() {
    const ready = followPreview && hasVideoFrame();
    followVideo.hidden = overlay.hidden = !ready;
    if (!ready) clearBoxes();
    if (followPreview) {
      cameraPlaceholder.hidden = ready;
      cameraPlaceholder.textContent = "正在等待双目画面…";
      cameraStream.hidden = true;
    } else {
      cameraPlaceholder.textContent = "摄像头未打开";
    }
    updateControls();
  }

  function drawBoxes(result) {
    if (!followPreview || !hasVideoFrame() || !result || result.stamp === lastBoxStamp ||
        followVideo.videoWidth !== overlay.width || followVideo.videoHeight !== overlay.height) return;
    lastBoxStamp = result.stamp;
    clearBoxes();
    if (!Array.isArray(result.boxes) || !(result.ttl_ms > 0)) return;
    pen.font = "bold 17px sans-serif";
    // Draw the selected target last so its range stays legible when boxes overlap.
    const boxes = [...result.boxes].sort((a, b) => Number(!!a.locked) - Number(!!b.locked));
    for (const {box, roi, meters, locked, range_source} of boxes) {
      if (![box, roi].every(r => Array.isArray(r) && r.length === 4 && r.every(Number.isFinite))) continue;
      pen.lineWidth = 3;
      pen.strokeStyle = locked ? "#36f493" : "#ffad33";
      pen.strokeRect(...box);
      pen.lineWidth = 1;
      pen.strokeStyle = "#39e4ff";
      pen.strokeRect(...roi);
      // The button controls availability. Only this box tells us which sensor supplied the distance.
      const valid = Number.isFinite(meters) && meters > 0;
      const distance = valid ? meters.toFixed(2) + " m" : "-- m";
      const source = locked && valid && (range_source === "uwb" ? "UWB" : range_source === "depth" ? "深度" : "");
      const badge = source ? Math.ceil(pen.measureText(source).width) + 12 : 0;
      const width = badge + Math.ceil(pen.measureText(distance).width) + 12;
      const x = Math.max(1, Math.min(overlay.width - width - 1, box[0]));
      const y = Math.max(0, Math.min(overlay.height - 24, box[1] - 24));
      pen.fillStyle = "#071116ed";
      pen.fillRect(x, y, width, 24);
      if (source) {
        pen.fillStyle = range_source === "uwb" ? "#ffc251" : "#56e5ff";
        pen.fillRect(x, y, badge, 24);
        pen.fillStyle = "#071116";
        pen.fillText(source, x + 6, y + 18);
      }
      pen.fillStyle = "#fff";
      pen.fillText(distance, x + badge + 6, y + 18);
    }
    boxTimeout = window.setTimeout(clearBoxes, Math.min(250, result.ttl_ms));
  }

  function signalVideo(robot, payload) {
    return request(api("follow/video", robot), {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload), keepalive: Boolean(payload.close),
    }, 8000);
  }

  // The gateway permits one viewer. Keep this tab's session ID until a DELETE
  // succeeds, so a lost connection or a reload cannot leave our own viewer blocking retries.
  const videoIds = new Map();
  function videoId(robot, id) {
    const key = "go2-follow-" + robot;
    if (id === undefined) {
      try { return sessionStorage.getItem(key) || videoIds.get(robot); }
      catch (_) { return videoIds.get(robot); }
    }
    if (id) videoIds.set(robot, id);
    else videoIds.delete(robot);
    try {
      if (id) sessionStorage.setItem(key, id);
      else sessionStorage.removeItem(key);
    } catch (_) { /* Storage may be unavailable in private browsing. */ }
  }

  async function releaseVideo(robot, id) {
    try {
      const {ok} = await signalVideo(robot, { close: id });
      if (ok && videoId(robot) === id) videoId(robot, null);
      return ok;
    } catch (_) { return false; }
  }

  function closeVideo() {
    window.clearTimeout(videoRetry);
    videoRetry = 0;
    const previous = videoSession;
    videoSession = null;
    lastBoxStamp = "";
    if (previous) {
      window.clearTimeout(previous.watch);
      if (previous.callback != null) followVideo.cancelVideoFrameCallback?.(previous.callback);
      previous.connection.close();
      if (previous.id) releaseVideo(previous.robot, previous.id);
    }
    followVideo.ontimeupdate = null;
    followVideo.srcObject = null;
    renderFollowVideo();
  }

  async function openVideo() {
    if (videoSession || videoRetry || !followPreview || switchingRobot || document.hidden) return;
    // Wait for stereo on first open. A returning viewer may reconnect while depth recovers.
    if (!followReady && !previewPresented) return;
    if (!window.RTCPeerConnection) {
      cameraStatus.textContent = "此浏览器不支持 WebRTC 视频";
      return;
    }
    const connection = new RTCPeerConnection({ iceServers: [] });
    const current = {connection, robot: selectedRobot, frameAt: 0};
    videoSession = current;
    const active = () => videoSession === current && followPreview && selectedRobot === current.robot;
    const retry = () => {
      if (!active()) return;
      closeVideo();
      videoRetry = window.setTimeout(() => {
        videoRetry = 0;
        openVideo();
      }, 750);
    };
    connection.onconnectionstatechange = () => {
      if (["failed", "closed"].includes(connection.connectionState)) retry();
    };
    connection.ontrack = ({track}) => {
      if (!active()) return;
      track.onended = retry;
      followVideo.srcObject = new MediaStream([track]);
      followVideo.play().catch(retry);
      const presented = () => {
        if (!active()) return;
        current.frameAt = performance.now();
        previewPresented = true;
        if (followVideo.hidden) renderFollowVideo();
        current.callback = followVideo.requestVideoFrameCallback?.(presented);
      };
      if (followVideo.requestVideoFrameCallback) current.callback = followVideo.requestVideoFrameCallback(presented);
      else followVideo.ontimeupdate = presented;
    };
    try {
      const stale = videoId(current.robot);
      if (stale && !await releaseVideo(current.robot, stale)) return retry();
      if (!active()) return;
      connection.addTransceiver("video", { direction: "recvonly" });
      await connection.setLocalDescription(await connection.createOffer());
      await waitForIce(connection);
      if (!active()) return;
      const {ok, payload} = await signalVideo(current.robot, { sdp: connection.localDescription.sdp });
      if (!ok) return retry();
      current.id = payload.session;
      if (!active()) return releaseVideo(current.robot, current.id);
      videoId(current.robot, current.id);
      await connection.setRemoteDescription({ type: "answer", sdp: payload.sdp });
      const started = performance.now();
      const check = () => {
        if (!active()) return;
        if (!document.hidden && performance.now() - (current.frameAt || started) > 4000) return retry();
        renderFollowVideo();
        current.watch = window.setTimeout(check, 500);
      };
      check();
    } catch (_) { retry(); }
  }

  function showFollow(status) {
    const available = status.person_follow_available === true;
    followPreview = available && status.person_follow_preview === true;
    if (!followPreview) previewPresented = false;
    followAuto = followPreview && status.person_follow_enabled === true;
    followReady = followPreview && status.person_follow_ready === true;
    $("#follow-page").hidden = !available;
    uwbToggle.hidden = !available || typeof status.uwb_enabled !== "boolean";
    uwbToggle.disabled = !followPreview || !robotOnline || switchingRobot;
    uwbToggle.setAttribute("aria-pressed", String(!!status.uwb_enabled));
    uwbToggle.classList.toggle("selected", !!status.uwb_enabled);
    uwbToggle.textContent = !status.uwb_enabled ? "UWB 加强关" :
      (status.uwb_active ? "UWB 测距中" : status.uwb_ready ? "UWB 加强开" : "UWB 无信号");
    eisToggle.hidden = !available || !status.eis_available;
    eisToggle.disabled = !followPreview || !robotOnline || switchingRobot;
    eisToggle.setAttribute("aria-pressed", String(!!status.eis_enabled));
    eisToggle.classList.toggle("selected", !!status.eis_active);
    eisToggle.textContent = !status.eis_enabled ? "防抖关" :
      (followReady && !status.eis_active ? "防抖待命" : "防抖开");
    if (!available && $("#follow-page").classList.contains("selected")) {
      document.querySelector('[data-page="0"]').click();
    }
    $("#follow-preview").textContent = followPreview ? "关闭跟随画面" : "打开跟随画面";
    $("#follow-auto").textContent = followAuto ? "停止跟随" : "开始跟随";
    $("#follow-auto").classList.toggle("selected", followAuto);
    if (followPreview) {
      renderFollowVideo();
      const mode = followAuto ? "自动跟随 · 前向避障" : "手动预览";
      cameraStatus.textContent = status.person_follow_error ||
        (followReady ? [mode, status.person_follow_hint].filter(Boolean).join(" · ") : "等待双目就绪");
      openVideo();
    } else if (videoSession || videoRetry) {
      closeVideo();
    } else {
      cameraPlaceholder.textContent = available && (status.person_follow_navigation_busy || status.navigation_enabled)
        ? "导航运行中，退出导航后可开启跟随" : "摄像头未打开";
    }
  }


  function updateControls() {
    document.querySelectorAll(".action-button").forEach((button) => {
      button.disabled = !controlEnabled() || sending ||
        (button.id === "follow-preview" && !followPreview && (cameraEnabled || cameraPending)) ||
        (button.id === "follow-auto" && !followAuto && (!followReady || !hasVideoFrame()));
    });
    cameraToggle.disabled = followPreview || switchingRobot || cameraPending || (!robotOnline && !cameraEnabled);
    lightToggle.disabled = !robotOnline || switchingRobot;
  }

  const networkSwitch = (() => {
    const local = () => applicationVerified && localRobot && selectedRobot === localRobot && !switchingRobot;
    async function networkRequest(data) {
      if (!local()) throw Error("请直接打开目标机器狗的网页");
      const session = robotGeneration;
      const {ok, payload} = await request("/api/network", {
        method: data ? "POST" : "GET", cache: "no-store",
        headers: {"Content-Type": "application/json", "X-Go2-Robot": localRobot},
        body: data ? JSON.stringify(data) : undefined,
      }, 3500);
      if (session !== robotGeneration || !local()) throw Error("设备已切换");
      if (!ok) throw Error(payload.error || "网络请求失败");
      return payload;
    }
    const networkButton = $("#network-toggle"), networkDialog = $("#network-dialog");
    const networkText = $("#network-detail"), confirmNetwork = $("#network-confirm");
    const networkTitle = $("#network-title"), dismissNetwork = $("#network-dismiss");
    let networkReadAt = -Infinity, networkInfo, networkSending = false, networkReading = false;

    function updateNetwork() {
      if (!ENABLE_NETWORK_SWITCH) return;
      if (!local()) {
        networkButton.textContent = "切换网络";
        return;
      }
      if (!networkInfo && performance.now() - networkReadAt > 8000) readNetwork();
      if (!networkInfo || networkInfo.robot !== localRobot) return;
      networkButton.textContent = networkInfo.message === "切换中" ? "切换中…" :
        networkInfo.target === "ap" ? "切到热点" : "切到 Wi-Fi";
      const self = robots.find(item => item.robot === localRobot);
      if (self) Object.assign(self, {network_mode:networkInfo.mode, ssid:networkInfo.ssid});
    }

    async function readNetwork() {
      if (!ENABLE_NETWORK_SWITCH || !local() || networkReading || networkSending) return;
      networkReading = true;
      networkReadAt = performance.now();
      try {
        const info = await networkRequest();
        if (local() && info.robot === localRobot) {
          networkInfo = info;
          updateNetwork();
        }
      } catch (_) { /* Show connection errors when the user opens the dialog. */ }
      finally { networkReading = false; }
    }

    async function openNetworkDialog() {
      if (networkSending || networkDialog.open) return;
      networkTitle.textContent = "切换网络";
      networkText.textContent = "正在读取当前网络…";
      dismissNetwork.textContent = "取消";
      confirmNetwork.hidden = true;
      networkDialog.showModal();
      const session = robotGeneration;
      try {
        const info = await networkRequest();
        if (!networkDialog.open || session !== robotGeneration) return;
        if (!local() || info.robot !== localRobot) throw Error("请直接打开目标机器狗的网页");
        networkInfo = info;
        updateNetwork();
        if (info.message === "切换中") throw Error("网络正在切换，请稍后重新连接。");
        networkTitle.textContent = info.target === "ap" ? "切换到热点模式？" : "切换到 Wi-Fi 模式？";
        const label = info.target === "ap" ? "热点" : " Wi-Fi ";
        const notice = "请手动连接" + label + "「" + info.name + "」后打开";
        const url = "http://" + info.host + ":8082/";
        networkText.textContent = "将断开「" + info.ssid + "」。\n" + notice + "\n" + url;
        confirmNetwork.hidden = false;
        confirmNetwork.onclick = async () => {
          if (networkSending || session !== robotGeneration || !local()) return;
          networkSending = true;
          dismissNetwork.textContent = "关闭";
          confirmNetwork.hidden = true;
          networkText.textContent = "正在提交切换请求…";
          try {
            await networkRequest({robot:info.robot,target:info.target,name:info.name,confirmed:true});
            networkInfo.message = "切换中";
            networkButton.textContent = "切换中…";
            networkTitle.textContent = "正在切换网络";
            networkText.textContent = notice + "\n" + url + "\n若切换失败，请重新连接原网络。";
            setTimeout(readNetwork, 4500);
          } catch (err) {
            networkTitle.textContent = "未收到切换确认";
            networkText.textContent = err.message;
          } finally {
            dismissNetwork.textContent = "关闭";
            networkSending = false;
          }
        };
      } catch (err) {
        networkText.textContent = err.message;
        dismissNetwork.textContent = "关闭";
      }
    }
    if (ENABLE_NETWORK_SWITCH) {
      networkButton.hidden = false;
      networkButton.addEventListener("click", openNetworkDialog);
      dismissNetwork.onclick = () => networkDialog.close();
      networkDialog.addEventListener("close", () => { confirmNetwork.onclick = null; });
      window.setInterval(() => { if (!document.hidden && local()) readNetwork(); }, 30000);
    }

    return {updateNetwork};
  })();

  function renderRobots() {
    networkSwitch.updateNetwork();
    const currentIds = new Set(robots.map((robot) => robot.robot));
    robotsList.querySelectorAll("[data-robot]").forEach((button) => {
      if (!currentIds.has(button.dataset.robot)) button.remove();
    });
    for (const robot of robots) {
      let button = robotsList.querySelector(`[data-robot="${robot.robot}"]`);
      if (!button) {
        button = document.createElement("button");
        button.type = "button";
        button.dataset.robot = robot.robot;
        button.append(document.createElement("strong"), document.createElement("span"), document.createElement("small"));
        button.addEventListener("click", () => selectRobot(robot.robot));
        robotsList.append(button);
      }
      button.className = `robot-card${robot.robot === selectedRobot ? " selected" : ""}`;
      const name = button.querySelector("strong");
      name.textContent = robot.name;
      const status = button.querySelector("span");
      status.textContent = robot.connected ? "在线" : "未连接";
      status.className = robot.connected ? "robot-online" : "";
      const network = button.querySelector("small");
      network.textContent = robot.network_mode === "ap" ? `热点 · ${robot.ssid}`
        : robot.network_mode === "wifi" ? `Wi-Fi · ${robot.ssid}` : "当前网络不可达";
      button.disabled = !robot.connected || switchingRobot;
    }
    const selected = robots.find((robot) => robot.robot === selectedRobot);
    robotsButton.textContent = `${selected ? selected.name : "选择机器狗"} ▾`;
  }

  async function listRobots() {
    if (listingRobots) return;
    listingRobots = true;
    try {
      const response = await request("/api/robots", { cache: "no-store" });
      if (!response.ok) throw new Error("设备列表读取失败");
      const payload = response.payload;
      robots = payload.robots;
      localRobot = payload.local_robot;
      if (!selectedRobot) {
        selectedRobot = payload.local_robot;
        robotGeneration++;
      }
      const selected = robots.find((robot) => robot.robot === selectedRobot);
      if (selected && streamAlive()) selected.connected = robotOnline;
      connectControl();
    } catch (_) {
      // Discovery is advisory. A missed HTTP reply cannot stop a healthy data channel.
      connectControl();
    } finally {
      listingRobots = false;
      updateControls();
      renderRobots();
    }
  }

  async function selectRobot(robot) {
    if (switchingRobot) return;
    if (robot === selectedRobot) {
      robotsDialog.close();
      return;
    }
    switchingRobot = true;
    updateControls();
    stop();
    const previous = selectedRobot;
    // Each request captures its robot. Late responses cannot change the UI
    // or forward a pending mode/held joystick to the newly selected robot.
    robotGeneration++;
    if (previous && robotOnline) {
      try {
        await request(api("command", previous), {
          method: "POST", headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ axes: [0, 0, 0] }),
        });
        if (cameraEnabled) {
          await request(api("camera/toggle", previous), {
            method: "POST", headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ enabled: false }),
          });
        }
      } catch (_) { /* The previous controller also has its command watchdog. */ }
    }
    disconnectControl();
    selectedRobot = robot;
    sending = false;
    robotOnline = false;
    showFollow({});
    cameraEnabled = false;
    cameraPending = false;
    cameraRevision++;
    cameraStream.removeAttribute("src");
    cameraStream.hidden = true;
    cameraPlaceholder.hidden = false;
    cameraToggle.textContent = "打开摄像头";
    cameraToggle.classList.remove("selected");
    cameraStatus.textContent = "摄像头关闭";
    controlSource = "web";
    selectedMode = "terrain";
    pendingMode = null;
    document.querySelectorAll(".action-button").forEach((button) => button.classList.remove("selected"));
    switchingRobot = false;
    renderRobots();
    updateControls();
    robotsDialog.close();
    await checkStatus();
    connectControl();
  }

  function vibrate(duration = 18) {
    if (navigator.vibrate) navigator.vibrate(duration);
  }

  function flash(button) {
    button.classList.add("pressed");
    window.setTimeout(() => button.classList.remove("pressed"), 160);
  }

  function setConnection(ok, text = ok ? (controlSource === "sbus" ? "遥控器控制" : "网页控制") : "未连接") {
    connection.classList.toggle("online", ok);
    connection.classList.toggle("offline", !ok);
    connection.querySelector("b").textContent = text;
  }

  function showAxes() {
    $("#axes").textContent = `${axes[0].toFixed(2)} / ${axes[1].toFixed(2)}`;
  }

  function activeLimits() {
    return modeLimits[selectedMode] || conservativeLimits;
  }

  function reverseLimit() {
    return activeLimits()[0];
  }

  async function enterLandscape() {
    rotateMessage.textContent = "正在切换横屏…";
    try {
      if (!document.fullscreenElement && document.documentElement.requestFullscreen) {
        await document.documentElement.requestFullscreen({ navigationUI: "hide" });
      }
      if (screen.orientation && screen.orientation.lock) {
        await screen.orientation.lock("landscape");
      }
      if (window.matchMedia("(orientation: portrait)").matches) {
        rotateMessage.textContent = "请关闭手机竖屏锁定，然后将手机横置";
      }
    } catch (_) {
      rotateMessage.textContent = "浏览器未允许自动旋转，请关闭竖屏锁定后横置手机";
    }
  }

  function updateKeyboardAxes() {
    const active = activeLimits();
    const forward = Number(heldKeys.has("KeyW")) - Number(heldKeys.has("KeyS"));
    axes[0] = forward * (forward < 0 ? reverseLimit() : active[0]);
    axes[1] = (heldKeys.has("KeyA") ? active[1] : 0) - (heldKeys.has("KeyD") ? active[1] : 0);
    axes[2] = (heldKeys.has("KeyQ") ? active[2] : 0) - (heldKeys.has("KeyE") ? active[2] : 0);
    showAxes();
  }

  function sendCommand(force = false) {
    if (!applicationVerified || !selectedRobot || switchingRobot || (!httpSession && channel?.readyState !== "open")) return;
    if (controlSource === "sbus") {
      axes.fill(0);
      pendingMode = null;
    }
    if (document.hidden || !robotOnline) axes.fill(0);
    if (httpSession) {
      sendHttpAxes(httpSession, force);
    } else {
      if (channel.bufferedAmount > 4096) {
        disconnectControl();
        return;
      }
      try {
        channel.send(JSON.stringify({ axes: [...axes], seq: ++commandSequence }));
      } catch (_) {
        rtcFailed();
        return;
      }
    }
    if (pendingMode && !sending) {
      const mode = pendingMode;
      pendingMode = null;
      sendMode(mode);
    }
  }

  async function sendMode(mode) {
    if (sending) return;
    sending = true;
    updateControls();
    const generation = robotGeneration;
    const target = selectedRobot;
    try {
      const response = await request(api("mode", target), {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ mode }),
        cache: "no-store",
      }, 4000);
      if (generation !== robotGeneration) return;
      if (response.ok) {
        const result = response.payload;
        if (!result.accepted) $("#page-status").textContent = result.message;
      }
    } catch (_) {
      if (generation === robotGeneration) $("#page-status").textContent = "模式切换未确认，请重试";
    } finally {
      if (generation === robotGeneration) sending = false;
      updateControls();
    }
  }

  function showLight(enabled) {
    lightToggle.textContent = enabled ? "关闭白灯" : "打开白灯";
    lightToggle.classList.toggle("selected", enabled);
    lightToggle.setAttribute("aria-pressed", String(enabled));
  }

  async function toggleLight() {
    if (!robotOnline || switchingRobot) return;
    const generation = robotGeneration;
    lightToggle.disabled = true;
    try {
      const response = await request(api("light/toggle"), {
        method: "POST", headers: { "Content-Type": "application/json" }, body: "{}",
      });
      const payload = response.payload;
      if (generation !== robotGeneration) return;
      if (!response.ok || !payload.success) throw new Error(payload.message || "白灯切换失败");
      showLight(Boolean(payload.white_light_enabled));
    } catch (error) {
      if (generation === robotGeneration) $("#page-status").textContent = error.message;
    } finally {
      updateControls();
    }
  }

  async function checkStatus() {
    if (!selectedRobot || switchingRobot) return;
    const generation = robotGeneration;
    if (checkingStatus === generation) return;
    checkingStatus = generation;
    const previewRevision = cameraRevision;
    try {
      const response = await request(api("status"), { cache: "no-store" });
      if (generation !== robotGeneration) return;
      if (response.ok) {
        const payload = response.payload;
        if (generation !== robotGeneration) return;
        if (payload.robot !== selectedRobot) return;
        const source = payload.control_source || "web";
        if (!streamAlive() && source !== controlSource) {
          axes.fill(0);
          heldKeys.clear();
          pendingMode = null;
          showAxes();
        }
        if (!streamAlive()) controlSource = source;
        showLight(Boolean(payload.white_light_enabled));
        showFollow(payload);
        if (!followPreview && !cameraPending && previewRevision === cameraRevision) showCamera(payload.camera);
        updateControls();
      } else {
        connectControl();
      }
    } catch (_) {
      if (generation === robotGeneration) {
        connectControl();
      }
    } finally {
      if (checkingStatus === generation) checkingStatus = null;
    }
  }

  function stop() {
    heldKeys.clear();
    axes.fill(0);
    showAxes();
    document.querySelectorAll(".joystick").forEach((stick) => {
      stick.dispatchEvent(new Event("go2-stick-reset"));
      stick.querySelector(".knob").style.transform = "translate(0px, 0px)";
      stick.classList.remove("active");
    });
    sendCommand(true);
  }

  function bindJoystick(element, kind) {
    const knob = element.querySelector(".knob");
    let pointer = null;

    function update(event) {
      const rect = element.getBoundingClientRect();
      const radius = rect.width * 0.34;
      let x = event.clientX - rect.left - rect.width / 2;
      let y = event.clientY - rect.top - rect.height / 2;
      if (kind === "yaw") y = 0;
      const length = Math.hypot(x, y);
      if (length > radius) {
        x = x / length * radius;
        y = y / length * radius;
      }
      knob.style.transform = `translate(${x}px, ${y}px)`;
      if (kind === "move") {
        const active = activeLimits();
        axes[0] = -y / radius * (y > 0 ? reverseLimit() : active[0]);
        axes[1] = -x / radius * active[1];
      } else {
        axes[2] = -x / radius * activeLimits()[2];
      }
      showAxes();
    }

    function release(event) {
      if (pointer === null || (event && event.pointerId !== pointer)) return;
      if (element.hasPointerCapture(pointer)) element.releasePointerCapture(pointer);
      pointer = null;
      element.classList.remove("active");
      knob.style.transform = "translate(0px, 0px)";
      if (kind === "move") axes[0] = axes[1] = 0;
      else axes[2] = 0;
      showAxes();
      sendCommand(true);
    }

    element.addEventListener("pointerdown", (event) => {
      if (!controlEnabled() || document.querySelector("dialog[open]")) return;
      event.preventDefault();
      pointer = event.pointerId;
      element.setPointerCapture(pointer);
      element.classList.add("active");
      vibrate(10);
      update(event);
    });
    element.addEventListener("pointermove", (event) => {
      if (!controlEnabled() || document.querySelector("dialog[open]")) return;
      if (event.pointerId === pointer) update(event);
    });
    element.addEventListener("pointerup", release);
    element.addEventListener("pointercancel", release);
    element.addEventListener("go2-stick-reset", () => release());
  }

  function showCamera(state) {
    if (typeof state?.enabled !== "boolean") return;
    cameraEnabled = state.enabled;
    cameraToggle.textContent = cameraEnabled ? "关闭摄像头" : "打开摄像头";
    cameraToggle.classList.toggle("selected", cameraEnabled);
    cameraToggle.setAttribute("aria-pressed", String(cameraEnabled));
    cameraPlaceholder.hidden = cameraEnabled;
    cameraStream.hidden = !cameraEnabled;
    cameraStatus.textContent = state.message || (cameraEnabled ? "摄像头已打开" : "摄像头关闭");
    if (cameraEnabled && state.webrtc_host) {
      const player = new URL(window.location.href);
      player.hostname = state.webrtc_host;
      player.port = String(state.webrtc_port);
      player.pathname = "/camera";
      player.search = "?controls=false&muted=true&autoplay=true&playsInline=true";
      player.hash = "";
      if (cameraStream.getAttribute("src") !== player.href) cameraStream.src = player.href;
    } else if (!cameraEnabled) cameraStream.removeAttribute("src");
    updateControls();
  }

  async function toggleCamera() {
    if (cameraToggle.disabled) return;
    const generation = robotGeneration;
    cameraPending = true;
    cameraRevision++;
    updateControls();
    flash(cameraToggle);
    try {
      const response = await request(api("camera/toggle"), {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ enabled: !cameraEnabled }),
        cache: "no-store",
      }, 9000);
      const payload = response.payload;
      if (generation !== robotGeneration) return;
      if (!response.ok) throw new Error(payload.error || "摄像头预览切换失败");
      showCamera(payload);
    } catch (error) {
      if (generation === robotGeneration) cameraStatus.textContent = `摄像头预览切换失败：${error.message}`;
    } finally {
      if (generation === robotGeneration) {
        cameraPending = false;
        cameraRevision++;
        updateControls();
        checkStatus();
      }
    }
  }

  connection.addEventListener("click", () => {
    if (!robotOnline) { nextConnectAt = 0; connectControl(); }
  });
  landscapeButton.addEventListener("click", enterLandscape);
  robotsButton.addEventListener("click", () => {
    stop();
    renderRobots();
    robotsDialog.showModal();
    listRobots();
  });
  $("#robots-close").addEventListener("click", () => robotsDialog.close());
  document.querySelectorAll(".action-button").forEach((button) => {
    button.addEventListener("click", () => {
      if (button.disabled || !controlEnabled()) return;
      let mode = button.dataset.mode;
      if (button.id === "follow-preview" && followPreview) mode = "stand";
      if (button.id === "follow-auto" && followAuto) mode = "person_follow_preview";
      if (["person_follow_preview", "person_follow", "navigation", "ai_agent", "passive", "passive_direct"].includes(mode)) {
        heldKeys.clear();
        axes.fill(0);
        showAxes();
      }
      selectedMode = mode === "person_follow_preview" ? "walk" : mode || "terrain";
      updateKeyboardAxes();
      document.querySelectorAll(".action-button").forEach((item) => item.classList.remove("selected"));
      button.classList.add("selected");
      pendingMode = mode || button.dataset.fallback || "stand";
      vibrate(25);
      sendCommand(true);
    });
  });

  document.querySelectorAll(".page-button").forEach((button) => {
    button.addEventListener("click", () => {
      const page = Number(button.dataset.page);
      document.querySelectorAll(".page").forEach((item, index) => item.classList.toggle("active", index === page));
      document.querySelectorAll(".page-button").forEach((item) => item.classList.remove("selected"));
      button.classList.add("selected");
      $("#page-status").textContent = `第 ${page + 1} 页 · 键盘 Q/W/E/A/S/D 可控制移动`;
    });
  });

  cameraToggle.addEventListener("click", toggleCamera);
  lightToggle.addEventListener("click", toggleLight);

  bindJoystick($("#move-stick"), "move");
  bindJoystick($("#turn-stick"), "yaw");
  document.addEventListener("keydown", (event) => {
    if (!controlEnabled() || document.querySelector("dialog[open]")) return;
    if (!driveKeys.has(event.code) || event.ctrlKey || event.metaKey || event.altKey) return;
    event.preventDefault();
    heldKeys.add(event.code);
    updateKeyboardAxes();
    sendCommand();
  });
  document.addEventListener("keyup", (event) => {
    if (!driveKeys.has(event.code)) return;
    event.preventDefault();
    heldKeys.delete(event.code);
    updateKeyboardAxes();
    sendCommand(true);
  });
  window.addEventListener("blur", stop);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) { stop(); closeVideo(); }
    else listRobots().then(checkStatus);
  });
  window.addEventListener("online", () => listRobots().then(checkStatus));
  window.addEventListener("pagehide", () => { stop(); closeVideo(); });

  showAxes();
  updateControls();
  listRobots().then(checkStatus);
  window.setInterval(sendCommand, 50);
  window.setInterval(checkStatus, 1000);
  window.setInterval(listRobots, 1000);
  window.setInterval(connectControl, 500);
})();
