using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEngine;
using UnityEngine.XR.Hands;

namespace L20Pico
{
    public static class PicoHandPacket
    {
        public const int PacketSize = 340;
        public const int JointCount = 26;
        public const byte Version = 1;
        public const XRHandJointID FirstJoint = XRHandJointID.Wrist;
        public const XRHandJointID LastJoint = XRHandJointID.LittleTip;

        const uint AllJointsMask = (1u << JointCount) - 1u;

        static readonly byte[] Magic =
        {
            (byte)'L', (byte)'2', (byte)'0', (byte)'P', (byte)'I', (byte)'C', (byte)'O', 0,
        };

        public static byte[] Encode(
            XRHand hand,
            byte handedness,
            uint sequence,
            ulong sourceTimeUs)
        {
            var tracked = hand.isTracked;
            var jointMask = 0u;
            var positions = new Vector3[JointCount];

            for (var jointIndex = 0; jointIndex < JointCount; jointIndex++)
            {
                var jointId = XRHandJointIDUtility.FromIndex(jointIndex);
                if (jointId < FirstJoint || jointId > LastJoint)
                    continue;

                if (tracked && hand.GetJoint(jointId).TryGetPose(out var pose))
                {
                    positions[jointIndex] = pose.position;
                    jointMask |= 1u << jointIndex;
                }
                else
                {
                    positions[jointIndex] = Vector3.zero;
                }
            }

            return Encode(
                handedness,
                tracked,
                sequence,
                sourceTimeUs,
                jointMask,
                positions);
        }

        public static byte[] Encode(
            byte handedness,
            bool tracked,
            uint sequence,
            ulong sourceTimeUs,
            uint jointMask,
            IReadOnlyList<Vector3> positions)
        {
            if (handedness > 1)
                throw new ArgumentOutOfRangeException(nameof(handedness), "Handedness must be 0 (left) or 1 (right).");
            if (positions == null)
                throw new ArgumentNullException(nameof(positions));
            if (positions.Count != JointCount)
                throw new ArgumentException($"Positions must contain exactly {JointCount} joints.", nameof(positions));
            if ((jointMask & ~AllJointsMask) != 0)
                throw new ArgumentOutOfRangeException(nameof(jointMask), "Joint mask contains unsupported bits.");

            if (!tracked)
                jointMask = 0;

            using (var stream = new MemoryStream(PacketSize))
            using (var writer = new BinaryWriter(stream, Encoding.UTF8, true))
            {
                writer.Write(Magic);
                writer.Write(Version);
                writer.Write(handedness);
                writer.Write((ushort)(tracked ? 1 : 0));
                writer.Write(sequence);
                writer.Write(sourceTimeUs);
                writer.Write(jointMask);

                for (var jointIndex = 0; jointIndex < JointCount; jointIndex++)
                {
                    var position = (jointMask & (1u << jointIndex)) != 0
                        ? positions[jointIndex]
                        : Vector3.zero;
                    if (!IsFinite(position))
                        throw new ArgumentException($"Joint {jointIndex} position must be finite.", nameof(positions));

                    writer.Write(position.x);
                    writer.Write(position.y);
                    writer.Write(position.z);
                }

                writer.Flush();
                if (stream.Position != PacketSize)
                    throw new InvalidOperationException($"PICO hand packet must be exactly {PacketSize} bytes.");
                return stream.ToArray();
            }
        }

        static bool IsFinite(Vector3 value)
        {
            return !float.IsNaN(value.x) && !float.IsInfinity(value.x)
                && !float.IsNaN(value.y) && !float.IsInfinity(value.y)
                && !float.IsNaN(value.z) && !float.IsInfinity(value.z);
        }
    }
}
