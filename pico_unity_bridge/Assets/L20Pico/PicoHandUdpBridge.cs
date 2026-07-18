using System;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Text;
using UnityEngine;
using UnityEngine.XR;
using UnityEngine.XR.Hands;

namespace L20Pico
{
    public sealed class PicoHandUdpBridge : MonoBehaviour
    {
        public const int ProtocolPort = 15030;
        public const string DiscoverMessage = "L20_DISCOVER_V1";
        public const string ReadyMessage = "L20_READY_V1";

        const float DiscoveryIntervalSeconds = 1.0f;
        const int MaxReadyDatagramsPerFrame = 16;

        static readonly byte[] DiscoverBytes = Encoding.ASCII.GetBytes(DiscoverMessage);
        static readonly byte[] ReadyBytes = Encoding.ASCII.GetBytes(ReadyMessage);
        static readonly Vector3[] EmptyJointPositions = new Vector3[PicoHandPacket.JointCount];
        static readonly IPEndPoint BroadcastEndpoint =
            new IPEndPoint(IPAddress.Broadcast, ProtocolPort);
        static readonly List<XRHandSubsystem> HandSubsystems = new List<XRHandSubsystem>();

        UdpClient _udp;
        IPEndPoint _hostEndpoint;
        XRHandSubsystem _handSubsystem;
        bool _subscribed;
        bool _running;
        float _nextDiscoveryAt;
        uint _leftSequence;
        uint _rightSequence;

        public string Status { get; private set; } = "Stopped";

        public bool IsReady => _hostEndpoint != null;

        void Awake()
        {
            DontDestroyOnLoad(gameObject);
        }

        void OnEnable()
        {
            StartBridge();
        }

        void Update()
        {
            if (!_running)
                return;

            RefreshHandSubsystem();
            PollReadyMessages();
            if (_hostEndpoint == null && Time.unscaledTime >= _nextDiscoveryAt)
                SendDiscovery();
        }

        void StartBridge()
        {
            if (_running)
                return;

            try
            {
                _udp = new UdpClient(new IPEndPoint(IPAddress.Any, 0));
                _udp.EnableBroadcast = true;
                _udp.Client.Blocking = false;
                _hostEndpoint = null;
                _nextDiscoveryAt = 0.0f;
                _running = true;
                Status = "Searching for L20 host";
            }
            catch (SocketException error)
            {
                _udp?.Close();
                _udp?.Dispose();
                _udp = null;
                _running = false;
                Status = $"UDP unavailable: {error.SocketErrorCode}";
            }
        }

        void RefreshHandSubsystem()
        {
            if (_handSubsystem != null && _handSubsystem.running)
                return;

            UnsubscribeHandSubsystem();
            _handSubsystem = null;
            SubsystemManager.GetSubsystems(HandSubsystems);
            for (var index = 0; index < HandSubsystems.Count; index++)
            {
                var candidate = HandSubsystems[index];
                if (candidate != null && candidate.running)
                {
                    _handSubsystem = candidate;
                    SubscribeHandSubsystem();
                    break;
                }
            }
        }

        void SubscribeHandSubsystem()
        {
            if (_handSubsystem == null || _subscribed)
                return;

            _handSubsystem.updatedHands += OnUpdatedHands;
            _subscribed = true;
        }

        void UnsubscribeHandSubsystem()
        {
            if (_handSubsystem != null && _subscribed)
                _handSubsystem.updatedHands -= OnUpdatedHands;
            _subscribed = false;
        }

        void OnUpdatedHands(
            XRHandSubsystem subsystem,
            XRHandSubsystem.UpdateSuccessFlags updateSuccessFlags,
            XRHandSubsystem.UpdateType updateType)
        {
            if (updateType != XRHandSubsystem.UpdateType.Dynamic || _hostEndpoint == null)
                return;

            var sourceTimeUs = (ulong)(Time.realtimeSinceStartupAsDouble * 1_000_000.0);
            var leftJointsUpdated = (updateSuccessFlags
                & XRHandSubsystem.UpdateSuccessFlags.LeftHandJoints) != 0;
            var rightJointsUpdated = (updateSuccessFlags
                & XRHandSubsystem.UpdateSuccessFlags.RightHandJoints) != 0;
            unchecked
            {
                // Send both states on every Dynamic update. Missing fresh joint data is
                // encoded as untracked even if a provider retains its previous XRHand.
                SendHand(subsystem.leftHand, 0, ++_leftSequence, sourceTimeUs, leftJointsUpdated);
                SendHand(subsystem.rightHand, 1, ++_rightSequence, sourceTimeUs, rightJointsUpdated);
            }
        }

        void PollReadyMessages()
        {
            if (_udp == null)
                return;

            try
            {
                for (var datagramIndex = 0;
                     datagramIndex < MaxReadyDatagramsPerFrame;
                     datagramIndex++)
                {
                    if (_udp.Available <= 0)
                        break;
                    var source = new IPEndPoint(IPAddress.Any, 0);
                    var payload = _udp.Receive(ref source);
                    if (ByteArraysEqual(payload, ReadyBytes))
                    {
                        _hostEndpoint = source;
                        Status = $"Ready: {_hostEndpoint.Address}:{_hostEndpoint.Port}";
                    }
                }
            }
            catch (SocketException error) when (IsWouldBlock(error.SocketErrorCode))
            {
                // A nonblocking poll can race the last available datagram; retry next frame.
            }
            catch (SocketException error)
            {
                HandleNetworkFailure(error);
            }
            catch (ObjectDisposedException)
            {
                // StopBridge already owns shutdown.
            }
        }

        void SendDiscovery()
        {
            if (_udp == null)
                return;

            _nextDiscoveryAt = Time.unscaledTime + DiscoveryIntervalSeconds;
            try
            {
                _udp.Send(DiscoverBytes, DiscoverBytes.Length, BroadcastEndpoint);
                Status = "Searching for L20 host";
            }
            catch (SocketException error) when (IsWouldBlock(error.SocketErrorCode))
            {
                Status = "UDP busy; discovery will retry";
            }
            catch (SocketException error)
            {
                HandleNetworkFailure(error);
            }
        }

        void SendHand(
            XRHand hand,
            byte handedness,
            uint sequence,
            ulong sourceTimeUs,
            bool jointsUpdated)
        {
            if (_udp == null || _hostEndpoint == null)
                return;

            try
            {
                var packet = jointsUpdated && hand.isTracked
                    ? PicoHandPacket.Encode(hand, handedness, sequence, sourceTimeUs)
                    : PicoHandPacket.Encode(
                        handedness,
                        false,
                        sequence,
                        sourceTimeUs,
                        0,
                        EmptyJointPositions);
                _udp.Send(packet, packet.Length, _hostEndpoint);
            }
            catch (SocketException error) when (IsWouldBlock(error.SocketErrorCode))
            {
                Status = "UDP busy; pose dropped";
            }
            catch (SocketException error)
            {
                HandleNetworkFailure(error);
            }
            catch (ArgumentException error)
            {
                Status = $"Invalid XR hand pose: {error.Message}";
            }
        }

        void HandleNetworkFailure(SocketException error)
        {
            _hostEndpoint = null;
            _nextDiscoveryAt = 0.0f;
            Status = $"Network error {error.SocketErrorCode}; rediscovering";
        }

        static bool IsWouldBlock(SocketError error)
        {
            return error == SocketError.WouldBlock || error == SocketError.IOPending;
        }

        static bool ByteArraysEqual(byte[] left, byte[] right)
        {
            if (left == null || right == null || left.Length != right.Length)
                return false;
            for (var index = 0; index < left.Length; index++)
            {
                if (left[index] != right[index])
                    return false;
            }
            return true;
        }

        void StopBridge()
        {
            UnsubscribeHandSubsystem();
            _handSubsystem = null;
            _hostEndpoint = null;
            _running = false;
            if (_udp != null)
            {
                _udp.Close();
                _udp.Dispose();
                _udp = null;
            }
            Status = "Stopped";
        }

        void OnApplicationPause(bool pauseStatus)
        {
            if (pauseStatus)
                StopBridge();
            else if (isActiveAndEnabled)
                StartBridge();
        }

        void OnDisable()
        {
            StopBridge();
        }

        void OnApplicationQuit()
        {
            StopBridge();
        }

        void OnDestroy()
        {
            StopBridge();
        }
    }
}
