package org.team100.lib.targeting.network;

import java.nio.ByteBuffer;

import org.team100.lib.geometry.s2.Unit3d;
import org.wpilib.util.struct.Struct;

public class TargetStruct implements Struct<Target> {

    @Override
    public Class<Target> getTypeClass() {
        return Target.class;
    }

    @Override
    public String getTypeName() {
        return "Target";
    }

    @Override
    public int getSize() {
        return INT64_SIZE + Unit3d.struct.getSize() + FLOAT_SIZE;
    }

    @Override
    public String getSchema() {
        return "int64 timestamp; Unit3d sight; float range";
    }

    @Override
    public Struct<?>[] getNested() {
        return new Struct<?>[] { Unit3d.struct };
    }

    @Override
    public Target unpack(ByteBuffer bb) {
        long timestamp = bb.getLong();
        Unit3d bearing = Unit3d.struct.unpack(bb);
        float range = bb.getFloat();
        return new Target(timestamp, bearing, range);
    }

    @Override
    public void pack(ByteBuffer bb, Target value) {
        bb.putLong(value.getTimestamp());
        Unit3d.struct.pack(bb, value.bearing());
        bb.putFloat(value.range());
    }

}
