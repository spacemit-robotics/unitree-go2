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
    site.leave();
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
    site.restore();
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
      if (button.disabled) return;
      const page = Number(button.dataset.page);
      document.querySelectorAll(".page").forEach((item, index) => item.classList.toggle("active", index === page));
      document.querySelectorAll(".page-button").forEach((item) => item.classList.remove("selected"));
      button.classList.add("selected");
      site.show(page);
      checkStatus();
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

  // Pages 6/7 are scoped to this board.
  const site = (() => {
    const box = $("#workspace"), app = $(".app"), note = $("#site-info");
    const canvas = $("#site-map"), ctx = canvas.getContext("2d"), eye = $("#left-eye img");
    const target = $("#target"), dialog = $("#site-dialog");
    const picker = $("#goal-places");
    const actionDialog = $("#site-action"), actionInput = actionDialog.querySelector("input");
    const button = name => document.querySelector('[data-job="' + name + '"]');
    const root = location.protocol + "//" + location.hostname + ":8084";
    const labels = {off:"服务已停止", agent:"普通 Agent", both:"Agent + 导航", nav:"独立导航", mapping:"正在录制", building:"离线建图"};
    let inspected = -1; // Read-only highlight for Agent + navigation. Never a goal.
    let page = 0, state, chosen, zoom = 1, center, map, imageKey, transform, cachedNames;
    let polling = false, imaging = false, busy = false, expanded = false, requestId = 0;
    let until = 0, down, pendingFrame = false, unlocking = false;
    const local = () => applicationVerified && localRobot && selectedRobot === localRobot && !switchingRobot;
    const shown = () => page >= 5 && local() && !document.hidden;
    const report = (text, ms = 3800) => {

      until = Date.now() + ms;
      note.textContent = text;
    };
    async function call(path, data, binary = false) {
      if (!local()) throw Error("请直接打开目标机器狗的网页");
      const session = robotGeneration;
      const ctl = new AbortController(), timer = setTimeout(() => ctl.abort(), 3500);
      try {
        const response = await fetch(root + "/" + path, {
          headers: data ? {"Content-Type":"application/json"} : {},
          method: data ? "POST" : "GET", body: data ? JSON.stringify(data) : undefined,
          signal:ctl.signal, cache:"no-store", credentials:"omit", keepalive:data?.action === "cancel",
        });
        if (!response.ok) throw Error((await response.json()).error || "请求失败");
        const result = binary ? await response.blob() : await response.json();
        if (session !== robotGeneration || !local()) throw Error("设备已切换");
        return result;
      } finally { clearTimeout(timer); }
    }
    const post = (action,fields={}) => call("action",{action,...fields});
    function leave(keepPlace = false) {
      if (!keepPlace || !chosen?.name) chosen = null;
      inspected = -1;
      picker.hidden = true; down = null; expanded = false; requestId++;
      box.hidden = true;
      app.classList.remove("split","working");
      if (dialog.open) dialog.close();
      if (actionDialog.open) actionDialog.close();
      if (eye.src) URL.revokeObjectURL(eye.src);
      eye.removeAttribute("src"); eye.hidden = true;
    }
    function restore() {
      if (page < 5) return;
      state = null; until = 0; cachedNames = null;
      map?.close(); map = null; imageKey = null; transform = null;
      picker.replaceChildren();
      if (local()) show(page);
      layout(); draw();
    }
    function show(p) {
      if (page >= 5 || p >= 5) stop();
      leave(true); page = p;
      state = null;
      if (p < 5) return;
      box.hidden = false; app.classList.add("working");
      $("#site-title").textContent = p === 5 ? "服务与导航" : "建图与地点";
      note.textContent = !local() ? "请直接打开目标机器狗的网页" : "连接中…";
      layout();
      refresh();
    }
    function taskPanel(s){
      const rec=s.recording, task=rec || s.building, panel=$("#map-task");
      panel.hidden=!task;
      for(const id of ["zoom","closer","farther"])$("#"+id).hidden=!!task;
      if(!task)return;
      const bar=$("#map-progress"), count=task.count;
      const seconds=task.elapsed, pad=v=>String(v).padStart(2,"0");
      $("#map-time").textContent=pad(Math.floor(seconds/60))+":"+pad(seconds%60);
      $("#map-stage").textContent=rec ? "● 录制中" : task.cancelling ? "取消中…" : task.stage;
      bar.hidden=!!rec || !!task.cancelling;
      if(count && count[1]>0){
        bar.max=count[1];bar.value=count[0];
      }else bar.removeAttribute("value");
      const gib=n=>(n/1073741824).toFixed(1);
      $("#map-count").textContent=rec ? Math.round(rec.size/1048576)+" MB · 剩余 "+gib(rec.free)+" GiB" :
        count && count[1]>0 ? count.join(" / ")+" "+(task.unit||"帧")+" · "+Math.floor(100*count[0]/count[1])+"%" : "正在处理，请稍候";
      $("#map-help").textContent=rec ? "手动走过目标区域，停稳后点「停止并建图」" :
        "可离开页面，保持板卡通电。完成后到地图管理选用。";
    }
    function layout() {
      const wide = expanded && state?.mode !== "mapping";
      app.classList.toggle("split",wide);
      button("exit").hidden = !wide;
      const s=state || {}, mapping=s.mode==="mapping", visual=mapping || ["nav","both"].includes(s.mode);
      $("#site-split").className = visual ? "" : "single map-only";
      button("walk").hidden = !mapping;
      button("walk").disabled = busy || s.busy || s.base!=="stand" || s.navigation || s.ai;
      button("walk").textContent = s.base==="walk" ? "平地遥控中" : "平地遥控";
      const building=s.mode==="building";
      taskPanel(s);
      button("mapping").textContent=mapping ? "录制中…" : "开始录制";
      button("abort").classList.toggle("danger",building);
      button("abort").hidden=!(mapping || building);
      button("abort").textContent=building ? "取消建图" : "只保存录像";
      button("abort").disabled=busy || s.busy || !!s.building?.cancelling || !!s.building?.finalizing;
      button("save").textContent=building ? "建图中…" : "停止并建图";
      const agentActive=["agent","both"].includes(s.mode);
      button("unlock").textContent=unlocking ? "正在解除…" :
        agentActive && s.agent?.latch?.latched===false ? "锁存已解除" : "解除锁存";
      const aiSelected=s.ai && !s.navigation, navSelected=s.navigation && !s.ai;
      const inGait=s.base==="walk";
      const canSwitch=agentActive && s.agent_service==="active" && s.agent?.boot &&
        s.agent.ready && s.agent.stopped && s.agent.active_actions?.length===0 && !s.armed &&
        (s.mode==="agent" || ["idle","completed","failed"].includes(s.progress));
      const pending=["activating","deactivating","transition","unknown"].includes(s.agent_service);
      for(const name of ["agent","both","nav"]){
        const running=s.mode===name;
        const badge=s.busy || pending ? "处理中" : s.agent_service==="degraded" ? "异常" : "运行中";
        button(name).textContent=labels[name]+(running ? " · "+badge : "");
      }
      const ready=s.sites?.some(m=>m.key===s.site && m.ready);
      const nav=s.mode==="nav" && page===5;
      $("#empty-map").textContent=mapping || s.picture ? "等待点云" :
        !state ? "连接中…" : s.sites.length ? "请在第 7 页选择可导航的地图" :
        page===5 ? "暂无地图，可使用普通 Agent" : "暂无地图，点击「开始录制」采集第一张地图";
      const lookup=s.mode==="both" && page===5;
      button("goal").hidden=button("cancel").hidden=!nav;
      target.hidden=!(nav || lookup);
      target.disabled=(!lookup && (!nav || !!s.armed)) || !s.places?.length;
      picker.setAttribute("aria-label",lookup ? "地点编号与名称" : "选择目的地");
      if(target.disabled)picker.hidden=true;
      const selected=lookup ? inspected : chosen?.name ? s.places?.findIndex(isChosen) : -1;
      const caption=selected>=0 ? (selected+1)+" · "+s.places[selected].name : lookup ? "地点对照" : "选地点";
      target.textContent=picker.hidden ? caption+" ▾" : "收起地点 ▴";
      target.classList.toggle("selected",selected>=0);
      target.setAttribute("aria-expanded",String(!picker.hidden));
      button("cancel").disabled=!s.armed;
      button("goal").disabled=!nav || !!s.clearing || !picker.hidden || !navSelected || !inGait || !s.stable || !s.position ||
        !chosen || !!s.armed || busy || s.busy || s.generation!==chosen.generation || s.site!==chosen.site;
      button("goal").textContent=s.clearing?"清除路线中…":"确认出发";
      for(const name of ["agent","both","nav","mapping","stop","save","preview","mark","places","maps","unlock","screen"]){
        const b=button(name);
        b.classList.toggle("selected",s.mode===name);
        b.disabled=!local() || !state || busy || s.busy ||
          (["nav","mapping"].includes(name) && (pending || s.mode!=="off")) ||
          (["agent","both"].includes(name) && (pending || !aiSelected || !inGait ||
            (s.mode!=="off" && (!canSwitch || s.mode===name)))) ||
          (name==="nav" && !(navSelected && inGait)) ||
          (name==="mapping" && (s.ai || s.navigation)) ||
          (["nav","both","places"].includes(name) && !ready) ||
          (name==="preview" && (!s.sites?.length || mapping || building)) ||
          (name==="screen" && !s.picture && !visual) ||
          (name==="save" && !mapping) || (name==="stop" && ["off","mapping","building"].includes(s.mode)) ||
          (name==="stop" && agentActive && !s.agent?.boot) ||
          (name==="unlock" && (unlocking || !agentActive || s.agent_service!=="active" || !s.agent?.latch?.latched)) ||
          (name==="screen" && mapping) ||
          (name==="mark" && !(s.mode==="both" && s.stable));
      }
    }
    function isChosen(p){
      return !!chosen?.name && chosen.name===p.name && chosen.xyz[0]===p.x && chosen.xyz[1]===p.y && chosen.xyz[2]===p.yaw;
    }
    function drawNumbers(places,at,width,height){
      const points=places.map(p=>at([p.x,p.y]));
      const labels=[];
      ctx.textAlign="center";ctx.textBaseline="middle";ctx.font="bold 12px sans-serif";
      // Keep labels clear of nearby waypoints, including almost coincident marks.
      points.forEach(([x,y],i)=>{
        if(x<0 || y<0 || x>width || y>height)return;
        const text=String(i+1), radius=Math.max(9,Math.ceil(ctx.measureText(text).width/2)+3);
        let best;
        for(const distance of [17,28,40]){
          for(const [dx,dy] of [[1,0],[-1,0],[0,-1],[0,1],[.71,-.71],[-.71,.71],[.71,.71],[-.71,-.71]]){
            const a=Math.max(radius+1,Math.min(width-radius-1,x+dx*distance));
            const b=Math.max(radius+1,Math.min(height-radius-1,y+dy*distance));
            const cost=points.filter(([u,v])=>Math.hypot(u-a,v-b)<radius+5).length+
              labels.filter(l=>Math.hypot(l.a-a,l.b-b)<radius+l.radius+2).length*2;
            if(!best || cost<best.cost)best={a,b,cost,radius};
            if(!cost)break;
          }
          if(!best.cost)break;
        }
        labels.push(best);
        const {a,b}=best,selected=state.mode==="both" ? inspected===i : isChosen(places[i]);
        ctx.strokeStyle=selected?"#ffb044":"#f4faff";ctx.lineWidth=1.2;
        ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(a,b);ctx.stroke();
        ctx.fillStyle=selected?"#ffb044":"#0c212b";
        ctx.beginPath();ctx.arc(a,b,radius,0,Math.PI*2);ctx.fill();ctx.stroke();
        ctx.fillStyle=selected?"#132029":"#fff";ctx.fillText(text,a,b+.5);
      });
    }
    function draw(){
      const width=canvas.clientWidth, height=canvas.clientHeight;
      if(!width || !height)return;
      const d=Math.min(devicePixelRatio||1,2);
      canvas.width=width*d;canvas.height=height*d;ctx.scale(d,d);
      $("#empty-map").hidden=!!map;
      if(!map || !transform)return;
      const [l,t,r,w,h]=transform;
      const scale=Math.min(width/w,height/h)*zoom;
      const [cx,cy]=center || [l+r*w/2,t-r*h/2];
      const at=([x,y])=>[width/2+(x-cx)*scale/r,height/2+(cy-y)*scale/r];
      canvas.world=(x,y)=>[cx+(x-width/2)*r/scale,cy-(y-height/2)*r/scale];
      ctx.drawImage(map,...at([l,t]),w*scale,h*scale);
      function dot(p,color,radius){
        const [x,y]=at(p);
        ctx.fillStyle=color;ctx.strokeStyle="#06232b";ctx.lineWidth=1.4;
        ctx.beginPath();ctx.arc(x,y,radius,0,2*Math.PI);ctx.fill();ctx.stroke();
        if(p.length>2){ctx.strokeStyle=color;ctx.lineWidth=2.5;ctx.beginPath();ctx.moveTo(x,y);
          ctx.lineTo(x+14*Math.cos(p[2]),y-14*Math.sin(p[2]));ctx.stroke();}
      }
      const s=state;if(!s)return;
      const mapping=s.mode==="mapping";
      const line=mapping ? s.trail : s.route;
      if(line.length>1){
        ctx.beginPath();line.forEach((p,i)=>i?ctx.lineTo(...at(p)):ctx.moveTo(...at(p)));
        ctx.strokeStyle="#0d2730";ctx.lineWidth=5;ctx.stroke();ctx.strokeStyle="#6dffe0";ctx.lineWidth=2.4;ctx.stroke();
      }
      drawNumbers(s.places,at,width,height);
      for(const p of s.places)dot([p.x,p.y],"#ffffff",3);
      if(mapping && line.length)dot(line.at(-1),"#48ecda",5);
      if(s.position&&!mapping)dot(s.position,s.stable?"#48ecda":"#ffb65a",5);
      if(chosen)dot(chosen.xyz,"#ffb044",6);
    }
    const updateGoal = (p,name=null) => {
      chosen = p ? {xyz:p,name,generation:state.generation,site:state.site} : null;
      if(p)report("已选 "+(name || "("+p[0].toFixed(2)+", "+p[1].toFixed(2)+")")+
        (state.stable?" · 请核对实际位置与方向":" · 等待定位稳定，暂不能出发"),1800);
      draw();layout();
    };
    canvas.onpointerdown=e=>{
      if(!state || !map || !transform || !canvas.world || !e.isPrimary)return;
      canvas.setPointerCapture(e.pointerId);
      down=[e.offsetX,e.offsetY,...canvas.world(e.offsetX,e.offsetY),...canvas.world(canvas.clientWidth/2,canvas.clientHeight/2)];
    };
    canvas.onpointermove=e=>{
      if(!down || !e.isPrimary || !state || !transform)return;
      const dx=e.offsetX-down[0],dy=e.offsetY-down[1];
      if(zoom>1 || state.mode!=="nav"){
        const a=canvas.world(0,0),b=canvas.world(dx,dy);
        center=[down[4]+a[0]-b[0],down[5]+a[1]-b[1]]; draw();
      }
    };
    canvas.onpointercancel=()=>{down=null;};
    canvas.onpointerup=e=>{
      if(!down || !e.isPrimary || !state || !transform)return;
      const [x,y,gx,gy]=down;down=null;
      const distance=Math.hypot(e.offsetX-x,e.offsetY-y);
      if(state.mode!=="nav" || page!==5 || state.armed || (zoom>1 && distance>5))return;
      if(!state.position && distance<=6)return report("暂无朝向，请拖动指定方向或从列表选地点");
      updateGoal([gx,gy,distance>6?Math.atan2(y-e.offsetY,e.offsetX-x):state.position[2]]);
    };
    target.onclick=()=>{
      picker.hidden=!picker.hidden;
      if(!picker.hidden){
        for(const b of picker.children){
          const p=state.places[b.value];
          b.classList.toggle("selected",!!p && (state.mode==="both" ? inspected===Number(b.value) : isChosen(p)));
        }
        const row=picker.querySelector(".selected");
        picker.scrollTop=row ? row.offsetTop-(picker.clientHeight-row.offsetHeight)/2 : 0;
      }
      layout();
    };
    picker.onclick=e=>{
      const b=e.target.closest("button");
      if(!b || !picker.contains(b) || !state || page!==5 || picker.hidden)return;
      const p=state.places[Number(b.value)];
      if(state.mode==="both"){
        inspected=p ? Number(b.value) : -1;
        picker.hidden=true;
        layout();draw();
        target.focus({preventScroll:true});
        return;
      }
      if(state.mode!=="nav" || state.armed)return;
      picker.hidden=true;
      if(b.value==="clear")updateGoal(null);
      else if(p && p.name===b.textContent)updateGoal([p.x,p.y,p.yaw],p.name);
      target.focus({preventScroll:true});
    };
    $("#closer").onclick=()=>{zoom=Math.min(12,zoom*1.45);draw();};
    $("#farther").onclick=()=>{zoom=Math.max(1,zoom/1.45);draw();};
    $("#zoom").onclick=()=>{zoom=1;center=null;draw();};
    new ResizeObserver(draw).observe(canvas);
    async function cloud(s){
      const id=[s.mode,s.preview,s.revision].join(":");
      if(!s.picture){map?.close();map=null;imageKey="";transform=null;draw();return;}
      if(imageKey===id || imaging)return;
      imaging=true;
      try{
        const current=requestId;
        const next=await createImageBitmap(await call("cloud",null,true));
        if(current!==requestId || s.mode!==state?.mode){next.close();return;}
        map?.close();map=next;transform=s.picture;imageKey=id;draw();
      }catch(e){report(e.message);}finally{imaging=false;}
    }
    async function frame(){
      if(!shown() || pendingFrame || !["nav","both","mapping"].includes(state?.mode))return;
      pendingFrame=true;
      const current=requestId;
      try{
        const data=await call("frame",null,true);
        if(shown() && current===requestId){
          if(eye.src)URL.revokeObjectURL(eye.src);
          eye.src=URL.createObjectURL(data);eye.hidden=false;
        }
      }catch{eye.hidden=true;}finally{pendingFrame=false;}
    }
    function serviceHint(s){
      if(s.armed)return "导航执行中，离开网页后继续";
      if(s.clearing)return "已停止转发速度，正在清除旧路线…";
      if(s.cleared && !chosen && !s.busy)return s.navigation ? "旧路线已清除，请重新选点" : "旧路线已清除，请先切回导航档";
      if(s.busy || s.message.includes("失败") || s.message.includes("上次选用的地图不可用") || s.reason)return s.reason || s.message;
      if(s.agent_service==="activating")return "Agent 正在启动，请等待模型加载";
      if(["deactivating","transition"].includes(s.agent_service))return "正在同步 Agent 服务状态";
      if(s.agent_service==="unknown")return "无法读取 Agent 服务状态，请检查系统服务";
      if(s.agent_service==="degraded")return "Agent 组件异常，正在等待恢复，请检查服务状态";
      if(s.mode==="off" && s.agent_service==="failed")return "Agent 已异常退出，请核对状态后重新启动";
      if(s.mode==="mapping" || s.mode==="building" || /建图完成|录制中断|录制结束|已取消建图/.test(s.message) ||
        (page===6 && s.message.includes("已选择导航地图")))return s.message;
      if(page===6 && s.mode==="off")return s.ai || s.navigation ?
        "建图前请先接管，退出 AI 和导航档并停稳" : "建图无需已有地图";
      if(s.mode==="off"){
        if(s.preview && s.preview!==s.site)return "当前仅预览，请在第 7 页核对已选地图";
        if(!s.ai && !s.navigation)return "先在第 3 页选 AI 或导航档，再回第 6 页启动服务";
        if(s.base!=="walk")return "请等待档位生效";
        if(s.navigation)return s.site ? "导航档已选，可启动独立导航" : "请先在第 7 页选用可导航的地图";
        return "AI 档已选，启动后语音可触发动作";
      }
      if(s.mode==="nav")return s.navigation ?
        (s.stable ? (chosen?"核对目标与朝向后确认出发":"核对现场后选点，确认出发") :
          (chosen?"目标已保留，等待定位稳定":"可预选地点，等待定位稳定")) : "导航服务运行中，控制已退出";
      if(s.agent?.active_actions?.length || (s.mode==="both" && ["planning","global"].includes(s.progress)))
        return "动作或导航执行中，结束并停稳后可切换";
      if(s.agent?.latch?.latched)return "锁存中，排除原因并确认可独立制动后再解锁";
      if(s.agent?.motion_ready)return "语音控制已就绪";
      return s.ai ? "正在检查 Agent 控制权和状态" : "服务已运行，请在第 3 页选 AI 档，无需重新启动";
    }
    async function refresh(){
      if(!shown() || polling){if(!box.hidden)layout();return;}
      const current=requestId;polling=true;
      try{
        const s=await call("status");if(!shown() || current!==requestId)return;
        if(state?.mode!==s.mode || s.preview!==state?.preview){
          center=null;zoom=1;picker.hidden=true;imageKey=null;map?.close();map=null;transform=null;eye.hidden=true;
          if(s.mode==="nav" && page===5)expanded=true;
          if(s.mode==="off")expanded=false;
        }
        // Keep a map selection through tracking loss, but invalidate any open confirmation.
        if(chosen && (s.mode!=="nav" || s.site!==chosen.site || (s.preview && s.preview!==s.site) || s.armed)){
          chosen=null;
        }else if(chosen && (chosen.generation!==s.generation || (state?.stable && !s.stable) ||
                 (state?.navigation && !s.navigation) || (!state?.ai && s.ai))){
          chosen={...chosen,generation:s.generation};
        }
        state=s;
        const names=JSON.stringify([s.mode,s.site,s.preview,s.places]);
        if(names!==cachedNames){
          inspected=-1;
          cachedNames=names;picker.hidden=true;picker.replaceChildren();
          const addPlace=(name,value)=>{
            const b=document.createElement("button");
            b.type="button";b.textContent=name;b.value=value;
            if(value!=="clear")b.dataset.number=String(value+1);
            picker.append(b);
          };
          s.places.forEach((p,i)=>addPlace(p.name,i));
          addPlace(s.mode==="both" ? "清除高亮" : "清除选点","clear");
          if(chosen?.name){
            if(!s.places.some(isChosen))chosen=null;
          }
        }
        const gear=s.ai?" · AI 档":s.navigation?" · 导航档":"";
        const lock=s.agent?.latch?.latched?" · 锁存中":"";
        const previewing=s.preview && s.preview!==s.site;
        const siteName=(previewing?"预览 · ":"")+(s.sites.find(m=>m.key===s.preview)?.name || "");
        $("#site-title").textContent=labels[s.mode]+gear+lock+(s.recording || s.building ? " · "+(s.recording || s.building).name : siteName ? " · "+siteName : "");
        const currentInfo=s.mode==="mapping" ? s.tracking+" · "+s.frames+" 帧 · "+s.distance+" m" :
          ["nav","both"].includes(s.mode)?[s.localization,s.tracking,s.stable?"定位稳定":"请勿出发",s.cleared?"":s.progress].filter(Boolean).join(" · "):"";
        if(Date.now()>until)note.textContent=[currentInfo,serviceHint(s)].filter(Boolean).join(" ｜ ");
        note.classList.toggle("warn",s.message.includes("失败") || !!s.reason);
        layout();draw();cloud(s);
      }catch(e){
        if(current!==requestId)return;
        state=null;down=null;chosen=chosen?.name ? {...chosen} : null;eye.hidden=true;
        layout();report(e.message);
      }finally{polling=false;}
    }
    // Android WebViews can silently reject native JavaScript dialogs.
    $("#action-back").onclick=()=>actionDialog.close();
    function ask(name,fields,title,detail,label,inputLabel=""){
      const previous=state, request=requestId, goal=chosen;
      const accept=$("#action-accept");
      $("#action-title").textContent=title;
      $("#action-detail").textContent=detail;
      accept.textContent=label;
      accept.classList.toggle("danger",name==="remove" || (name==="abort" && previous.mode==="building"));
      actionInput.hidden=actionInput.disabled=!inputLabel;
      actionInput.placeholder="输入"+inputLabel;
      actionInput.setAttribute("aria-label",inputLabel);
      actionInput.value="";
      actionDialog.querySelector("form").onsubmit=event=>{
        event.preventDefault();
        if(!actionDialog.open)return;
        actionDialog.close();
        // Polling continues while the dialog is open. Never confirm a replacement task or target.
        if(request!==requestId || !shown())return;
        if(!state || state.mode!==previous.mode || state.site!==previous.site ||
           state.agent?.boot!==previous.agent?.boot ||
           state.new_map!==previous.new_map || state.building?.key!==previous.building?.key ||
           (name==="goal" && chosen!==goal)){
          report("任务或目标已变化，请重新选择");
          return;
        }
        if(inputLabel)fields.name=actionInput.value.trim();
        run(name,fields,true);
      };
      actionDialog.showModal();
      if(inputLabel)actionInput.focus();
    }
    async function action(name,fields={},confirmed=false){
      if(busy || actionDialog.open || !shown() || !state)return;
      const s=state;
      if(name==="screen" || name==="exit"){
        stop();expanded=name==="screen";layout();return;
      }
      if(name==="places" || name==="maps" || (name==="preview" && !fields.key)){
        if(s.mode!=="off" && name==="preview"){report("上方显示当前地图，切换预览请先停止服务");return;}
        list(name);return;
      }
      if(name==="cancel"){
        if(!s.armed || !s.goal_id)throw Error("请刷新导航状态");
        try{await post("cancel",{goal_id:s.goal_id});}
        catch(e){report("未确认取消，请核对设备状态 · "+e.message);}
        finally{refresh();}
        return;
      }
      if(!controlEnabled())throw Error("请先确认本机网页已连接并持有遥控权");
      if(s.busy)throw Error("请等待上一项操作结束");
      if(["agent","nav","both","mapping","unlock","goal","walk"].includes(name) && (heldKeys.size || axes.some(v=>v!==0)))throw Error("请先松开摇杆和方向键");
      if(["nav","both"].includes(name))fields={...fields,site:s.site};
      if(["agent","both"].includes(s.mode) && ["agent","both","stop","unlock","mark","remove"].includes(name)){
        if(!s.agent?.boot)throw Error("请等待 Agent 状态同步");
        fields={...fields,agent_boot:s.agent.boot,from_mode:s.mode};
      }
      if(!confirmed){
        if(name==="mapping")return ask(name,fields,"新建地图",
          "关闭跟随和相机预览，退出 AI 和导航档。录制时请手动走遍目标区域。","开始录制","地图名称");
        if(name==="rename")return ask(name,fields,"修改地图名称","输入新的地图名称，最多 32 个字。","保存名称","地图名称");
        if(name==="mark")return ask(name,fields,"在当前位置标记地点","请确认定位稳定，机器狗已停稳。","标记地点","地点名称");
        if(name==="remove")return ask(name,fields,"删除地点","从当前地图删除「"+fields.name+"」？","确认删除");
        if(name==="abort" && s.mode==="building")return ask(name,fields,"取消建图",
          "停止本次建图并保留录像，稍后可在地图管理中重新建图。","确认取消建图");
        if(name==="abort" || name==="save"){
          const save=name==="save";
          return ask(name,fields,save?"停止并建图":"只保存录像",
            "请确认机器狗已停稳，摇杆回中，跟随、AI 和导航档均已关闭。"+
            (save?"结束录制后将在后台建图。":"结束录制后保留录像，稍后可再建图。"),
            save?"停止并建图":"只保存录像");
        }
      }
      if(name==="unlock"){
        if(unlocking || page!==5 || !["agent","both"].includes(s.mode) || !s.agent?.latch?.latched)return;
        if(s.navigation || !!s.agent.owned!==!!s.ai)throw Error("请先退出导航档并等控制权稳定");
        if(!s.agent.ready || !s.agent.stopped || s.agent.active_actions?.length)throw Error("请等 Agent 就绪并停稳后再解除锁存");
        // The operator's explicit button press requests only an unlatch. The body
        // service still checks health and motion before accepting it.
        fields.confirmed=true;
        unlocking=true;
      }
      if(name==="walk"){
        if(s.base!=="stand" || s.ai || s.navigation)throw Error("请先手动站稳并退出其他档位");
        if(!confirmed)return ask(name,fields,"平地遥控",
          "确认已站稳、场地清空且能独立急停。进入平地行走后，使用原摇杆手动建图。","进入平地遥控");
        stop();document.querySelector('[data-mode="walk"]').click();
        return;
      }
      if(name==="goal"){
        if(typeof s.goal_id!=="string")throw Error("请更新板端导航服务");
        if(s.clearing)throw Error("正在清除旧路线，请稍候");
        if(!chosen || s.mode!=="nav" || s.armed || s.site!==chosen.site || s.generation!==chosen.generation)
          throw Error("先核对位置并重新选点");
        if(!s.stable || !s.position)throw Error("请等待定位稳定后重新确认");
        if(!s.navigation || s.ai || s.base!=="walk")throw Error("请先在第 3 页选导航档并重新核对位置");
        if(!confirmed)return ask(name,fields,"确认导航目标",
          (chosen.name ? (s.places.findIndex(isChosen)+1)+" · "+chosen.name+"　" : "")+"实机将移动至 ("+chosen.xyz[0].toFixed(2)+", "+chosen.xyz[1].toFixed(2)+")。离开网页或断网后仍会继续导航。请确认地图与现场一致、路径清空、有人可独立急停。","确认出发");
        fields={goal:chosen.xyz,site:chosen.site,generation:chosen.generation,confirmed:true,onboard:true};
      }
      busy=true;layout();report(name==="unlock"?"正在解除 Agent 锁存…":"请求已提交…",600);
      try{
        const request=requestId;
        await post(name,fields);
        if(name==="unlock"){
          // POST acknowledges queuing. Only a fresh status can confirm success.
          const seq=requestId;
          for(let i=0;i<12;i++){
            if(seq!==requestId || !shown())return;
            await new Promise(resolve=>setTimeout(resolve,200));
            const fresh=await call("status");
            if(seq!==requestId || !shown())return;
            if(fresh.busy)continue;
            if(fresh.agent?.boot!==fields.agent_boot)throw Error("Agent 已变化，请重新核对锁存状态");
            state=fresh;
            if(fresh.agent?.latch?.latched===false)report(fresh.ai?"Agent 锁存已解除，请核对语音控制状态":"锁存已解除，请在第 3 页选 AI 档");
            else report(fresh.message?.includes("失败") ? fresh.message : "未解除锁存，请核对 Agent 状态");
            return;
          }
          report("未确认解除结果，请查看锁存状态");
        }
        if(name==="goal" && request===requestId)chosen=null;
        if(name==="preview"){expanded=true;layout();}
      }finally{unlocking=false;busy=false;layout();refresh();}
    }
    function run(...args){action(...args).catch(e=>report(e.message));}
    function list(name){
      const places=name==="places";
      $("#list-title").textContent=places?"地点管理 · 在 Agent + 导航中编辑":name==="preview"?"地图预览":"地图管理 · 停止服务后可编辑";
      const container=$("#site-list");container.replaceChildren();
      const entries=places?state.places:name==="preview"?state.sites.filter(m=>!m.recording):state.sites;
      if(!entries.length)container.textContent=places?"本地图暂无标记":"暂无地图，请先开始建图";
      for(const item of entries){
        const row=document.createElement("div"),txt=document.createElement("span"),sub=document.createElement("small");
        txt.textContent=item.name;
        sub.textContent=places ? item.x.toFixed(2)+", "+item.y.toFixed(2) :
          (state.site===item.key?"当前 · ":"")+item.status+(item.poses?" · "+item.poses+" 位姿":"");
        txt.append(sub);row.append(txt);
        function add(text,cmd,enabled){
          const b=document.createElement("button");b.type="button";b.textContent=text;b.disabled=!enabled;
          b.onclick=()=>{dialog.close();run(cmd,places?{name:item.name}:{key:item.key});};row.append(b);
        }
        if(places)add("删除","remove",state.mode==="both" && state.stable);
        else if(item.recording)add("从录像建图","retry",!!item.retry && state.mode==="off");
        else if(name==="preview")add("查看","preview",state.mode==="off");
        else{
          add("选用","select",state.mode==="off"&&item.ready);
          add("改名","rename",state.mode==="off");
        }
        container.append(row);
      }
      dialog.showModal();
    }
    $("#list-close").onclick=()=>dialog.close();
    document.querySelectorAll("[data-job]").forEach(b=>b.onclick=()=>run(b.dataset.job));
    document.addEventListener("visibilitychange",()=>{
      if(document.hidden && actionDialog.open)actionDialog.close();
      if(!document.hidden)refresh();
    });
    window.setInterval(refresh,600);window.setInterval(frame,250);
    layout();
    return {show,leave,restore};
  })();

  showAxes();
  updateControls();
  listRobots().then(checkStatus);
  window.setInterval(sendCommand, 50);
  window.setInterval(checkStatus, 1000);
  window.setInterval(listRobots, 1000);
  window.setInterval(connectControl, 500);
})();
