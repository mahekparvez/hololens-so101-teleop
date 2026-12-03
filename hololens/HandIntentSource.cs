// Adapted from the user's hand_robot/hololens/HandIntentSource.cs.
using System;
using System.IO;
using System.Net.WebSockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using Microsoft.MixedReality.OpenXR;
using UnityEngine;
using UnityEngine.UI;

public sealed class HandIntentSource : MonoBehaviour
{
    [SerializeField] string baseUrl = "wss://robot.example.org";
    [SerializeField] bool rightHand = true;
    [SerializeField] RawImage robotCamera;
    [SerializeField] Text statusText;
    [SerializeField] Text jointText;

    readonly HandJointLocation[] joints = new HandJointLocation[HandTracker.JointCount];
    CancellationTokenSource lifetime;
    Texture2D texture;
    string key = "";
    bool clutch, releasePending, enable, recenter, stop;

    [Serializable] class Tick { public int v; public string kind, token; }
    [Serializable] class State { public int v; public string kind, reason; public float[] q; public bool local, enabled; }
    [Serializable] class Sample
    {
        public int v = 1, seq;
        public double time;
        public string kind, hand, token;
        public bool tracked, clutch, enable, recenter;
        public float[] position, rotation;
        public float pinch;
    }

    public void SetKey(string value) => key = value;
    public void PressClutch() => clutch = lifetime != null && !stop;
    public void ReleaseClutch()
    {
        clutch = false;
        releasePending = true;
    }
    public void EnableMotion() => enable = lifetime != null && !clutch && !stop;
    public void Recenter() => recenter = lifetime != null && !stop;
    public void StopMotion()
    {
        clutch = enable = recenter = false;
        stop = true;
    }

    public async void Connect()
    {
        if (lifetime != null || key.Length < 32) return;
        if (!Uri.TryCreate(baseUrl, UriKind.Absolute, out var uri) || uri.Scheme != "wss"
            || uri.AbsolutePath != "/" || uri.Query.Length != 0 || uri.UserInfo.Length != 0)
        {
            ShowStatus("Enter a WSS origin");
            return;
        }
        if (robotCamera == null || statusText == null || jointText == null)
        {
            Debug.LogError("Assign camera, status and joint-state widgets");
            return;
        }
        if (texture == null) texture = new Texture2D(2, 2, TextureFormat.RGB24, false);
        robotCamera.texture = texture;
        robotCamera.enabled = false;
        clutch = releasePending = enable = recenter = stop = false;
        var link = new CancellationTokenSource();
        lifetime = link;
        using (var motion = new ClientWebSocket())
        using (var video = new ClientWebSocket())
        {
            try
            {
                motion.Options.SetRequestHeader("Authorization", "Bearer " + key);
                video.Options.SetRequestHeader("Authorization", "Bearer " + key);
                ShowStatus("Connecting");
                var root = uri.GetLeftPart(UriPartial.Authority);
                using (var deadline = CancellationTokenSource.CreateLinkedTokenSource(link.Token))
                {
                    deadline.CancelAfter(5000);
                    await Task.WhenAll(motion.ConnectAsync(new Uri(root + "/motion"), deadline.Token),
                                       video.ConnectAsync(new Uri(root + "/video"), deadline.Token));
                }
                var input = MotionLoop(motion, link.Token);
                var feedback = VideoLoop(video, link.Token);
                await Task.WhenAny(input, feedback);
                link.Cancel();
                await Task.WhenAll(input, feedback);
            }
            catch (Exception)
            {
                ShowStatus("Disconnected. Release clutch and connect again.");
            }
            finally
            {
                link.Dispose();
                lifetime = null;
                clutch = releasePending = enable = recenter = stop = false;
                if (robotCamera != null) robotCamera.enabled = false;
                if (jointText != null) jointText.text = "";
            }
        }
    }

    async Task MotionLoop(ClientWebSocket socket, CancellationToken token)
    {
        int seq = 0;
        await Send(socket, "{\"v\":1,\"kind\":\"ready\"}", token);
        while (!token.IsCancellationRequested)
        {
            string json = await ReadText(socket, 750, token);
            var tick = JsonUtility.FromJson<Tick>(json);
            if (tick == null || tick.v != 1 || tick.kind != "tick" || string.IsNullOrEmpty(tick.token))
                throw new InvalidDataException("Invalid robot challenge");
            // Capture on the Unity thread after the server's fresh challenge arrives.
            Sample sample = Capture(++seq, tick.token);
            await Send(socket, JsonUtility.ToJson(sample), token);
        }
    }

    Sample Capture(int seq, string token)
    {
        var sample = new Sample
        {
            seq = seq, time = Time.realtimeSinceStartupAsDouble,
            token = token, hand = rightHand ? "Right" : "Left"
        };
        if (stop)
        {
            stop = false;
            sample.kind = "stop";
            return sample;
        }

        var tracker = rightHand ? HandTracker.Right : HandTracker.Left;
        bool tracked = tracker.TryLocateHandJoints(FrameTime.OnUpdate, joints)
            && joints[(int)HandJoint.Wrist].IsTracked
            && joints[(int)HandJoint.ThumbTip].IsTracked
            && joints[(int)HandJoint.IndexTip].IsTracked
            && joints[(int)HandJoint.MiddleProximal].IsTracked;
        var wrist = joints[(int)HandJoint.Wrist].Pose;
        float handSize = Vector3.Distance(wrist.position, joints[(int)HandJoint.MiddleProximal].Pose.position);
        if (!tracked || handSize < .015f)
        {
            clutch = enable = recenter = false;
            sample.kind = "lost";
            return sample;
        }
        sample.kind = "pose";
        sample.tracked = true;
        sample.clutch = clutch && !releasePending;
        releasePending = false;
        sample.enable = enable;
        sample.recenter = recenter;
        sample.position = new[] { wrist.position.x, wrist.position.y, wrist.position.z };
        sample.rotation = new[] { wrist.rotation.x, wrist.rotation.y, wrist.rotation.z, wrist.rotation.w };
        sample.pinch = Vector3.Distance(joints[(int)HandJoint.ThumbTip].Pose.position,
                                        joints[(int)HandJoint.IndexTip].Pose.position) / handSize;
        enable = recenter = false;
        return sample;
    }

    async Task VideoLoop(ClientWebSocket socket, CancellationToken token)
    {
        while (!token.IsCancellationRequested)
        {
            await Send(socket, "{\"kind\":\"frame\"}", token);
            var state = JsonUtility.FromJson<State>(await ReadText(socket, 1200, token));
            if (state == null || state.v != 1 || state.kind != "state" || state.q == null || state.q.Length != 6)
                throw new InvalidDataException("Invalid joint state");
            var jpeg = await Read(socket, WebSocketMessageType.Binary, 256 * 1024, 1200, token);
            if (!texture.LoadImage(jpeg)) throw new InvalidDataException("Invalid video image");
            robotCamera.enabled = true;
            ShowStatus((state.enabled ? "Enabled" : state.local ? "Local enable ready" : "Disarmed")
                        + " | " + state.reason);
            jointText.text = FormattableString.Invariant(
                $"Pan {state.q[0]:F2}  Lift {state.q[1]:F2}  Elbow {state.q[2]:F2}\nFlex {state.q[3]:F2}  Roll {state.q[4]:F2} rad  Grip {state.q[5]:P0}");
        }
    }

    static async Task<string> ReadText(ClientWebSocket socket, int ms, CancellationToken token)
        => Encoding.UTF8.GetString(await Read(socket, WebSocketMessageType.Text, 4096, ms, token));

    static async Task<byte[]> Read(ClientWebSocket socket, WebSocketMessageType type, int limit,
                                  int ms, CancellationToken token)
    {
        var buffer = new byte[8192];
        using (var stream = new MemoryStream())
        using (var deadline = CancellationTokenSource.CreateLinkedTokenSource(token))
        {
            deadline.CancelAfter(ms);
            WebSocketReceiveResult result;
            do
            {
                result = await socket.ReceiveAsync(new ArraySegment<byte>(buffer), deadline.Token);
                if (result.MessageType != type || stream.Length + result.Count > limit)
                    throw new InvalidDataException("Invalid WebSocket frame");
                stream.Write(buffer, 0, result.Count);
            } while (!result.EndOfMessage);
            return stream.ToArray();
        }
    }

    static async Task Send(ClientWebSocket socket, string json, CancellationToken token)
    {
        using (var deadline = CancellationTokenSource.CreateLinkedTokenSource(token))
        {
            deadline.CancelAfter(200);
            await socket.SendAsync(new ArraySegment<byte>(Encoding.UTF8.GetBytes(json)),
                                   WebSocketMessageType.Text, true, deadline.Token);
        }
    }

    void ShowStatus(string value) { if (statusText != null) statusText.text = value; }
    void OnDisable() => lifetime?.Cancel();
    void OnApplicationPause(bool paused) { if (paused) lifetime?.Cancel(); }
    void OnApplicationFocus(bool focused) { if (!focused) lifetime?.Cancel(); }
    void OnDestroy() { if (texture != null) Destroy(texture); }
}
