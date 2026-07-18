using System;
using System.Collections.Generic;
using System.Text;
using NUnit.Framework;
using UnityEngine;

namespace L20Pico.Tests
{
    public sealed class PicoHandPacketTests
    {
        static IReadOnlyList<Vector3> MakePositions()
        {
            var positions = new Vector3[PicoHandPacket.JointCount];
            for (var index = 0; index < positions.Length; index++)
                positions[index] = new Vector3(index + 0.25f, -index, index * 2.0f);
            return positions;
        }

        [Test]
        public void EncodeUsesExactHeaderSizeAndLittleEndianOffsets()
        {
            const uint sequence = 0x11223344;
            const ulong sourceTimeUs = 0x0102030405060708;
            const uint jointMask = (1u << PicoHandPacket.JointCount) - 1u;

            var packet = PicoHandPacket.Encode(
                1,
                true,
                sequence,
                sourceTimeUs,
                jointMask,
                MakePositions());

            Assert.That(packet.Length, Is.EqualTo(340));
            Assert.That(Encoding.ASCII.GetString(packet, 0, 8), Is.EqualTo("L20PICO\0"));
            Assert.That(packet[8], Is.EqualTo(1));
            Assert.That(packet[9], Is.EqualTo(1));
            Assert.That(BitConverter.ToUInt16(packet, 10), Is.EqualTo(1));
            Assert.That(BitConverter.ToUInt32(packet, 12), Is.EqualTo(sequence));
            Assert.That(BitConverter.ToUInt64(packet, 16), Is.EqualTo(sourceTimeUs));
            Assert.That(BitConverter.ToUInt32(packet, 24), Is.EqualTo(jointMask));
            Assert.That(BitConverter.ToSingle(packet, 28), Is.EqualTo(0.25f));
        }

        [Test]
        public void EncodeWritesZeroCoordinatesForUnavailableJoints()
        {
            const uint jointMask = 1u << 25;

            var packet = PicoHandPacket.Encode(0, true, 7, 9, jointMask, MakePositions());

            Assert.That(BitConverter.ToUInt32(packet, 24), Is.EqualTo(jointMask));
            Assert.That(BitConverter.ToSingle(packet, 28), Is.Zero);
            Assert.That(BitConverter.ToSingle(packet, 28 + 25 * 12), Is.EqualTo(25.25f));
        }

        [Test]
        public void EncodeUntrackedFrameClearsMaskAndAllCoordinates()
        {
            const uint allJoints = (1u << PicoHandPacket.JointCount) - 1u;

            var packet = PicoHandPacket.Encode(0, false, 1, 2, allJoints, MakePositions());

            Assert.That(BitConverter.ToUInt16(packet, 10), Is.Zero);
            Assert.That(BitConverter.ToUInt32(packet, 24), Is.Zero);
            for (var offset = 28; offset < packet.Length; offset += sizeof(float))
                Assert.That(BitConverter.ToSingle(packet, offset), Is.Zero);
        }

        [TestCase(2)]
        [TestCase(byte.MaxValue)]
        public void EncodeRejectsUnknownHandedness(byte handedness)
        {
            Assert.Throws<ArgumentOutOfRangeException>(() =>
                PicoHandPacket.Encode(handedness, true, 0, 0, 0, MakePositions()));
        }

        [Test]
        public void EncodeRejectsWrongPositionCount()
        {
            Assert.Throws<ArgumentException>(() =>
                PicoHandPacket.Encode(0, true, 0, 0, 0, Array.Empty<Vector3>()));
        }

        [Test]
        public void EncodeRejectsNonFiniteAvailableCoordinates()
        {
            var positions = (Vector3[])MakePositions();
            positions[0] = new Vector3(float.NaN, 0.0f, 0.0f);

            Assert.Throws<ArgumentException>(() =>
                PicoHandPacket.Encode(0, true, 0, 0, 1, positions));
        }
    }
}
