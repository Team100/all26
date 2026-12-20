package org.team100.lib.localization.network;

import java.nio.ByteBuffer;

import org.wpilib.util.struct.Struct;

public class FixStruct implements Struct<Fix> {

    @Override
    public Class<Fix> getTypeClass() {
        return Fix.class;
    }

    @Override
    public String getTypeName() {
        return "Fix";
    }

    @Override
    public int getSize() {
        return INT64_SIZE
                + FLOAT_SIZE + FLOAT_SIZE
                + FLOAT_SIZE + FLOAT_SIZE
                + FLOAT_SIZE + FLOAT_SIZE;
    }

    @Override
    public String getSchema() {
        return "int64 timestamp; "
                + "float x; float y; "
                + "float c11; float c12; "
                + "float c21; float c22; ";
    }

    @Override
    public Fix unpack(ByteBuffer bb) {
        long timestamp = bb.getLong();
        float x = bb.getFloat();
        float y = bb.getFloat();
        float c11 = bb.getFloat();
        float c12 = bb.getFloat();
        float c21 = bb.getFloat();
        float c22 = bb.getFloat();
        return new Fix(timestamp, x, y, c11, c12, c21, c22);
    }

    @Override
    public void pack(ByteBuffer bb, Fix value) {
        bb.putLong(value.timestamp);
        bb.putFloat(value.x);
        bb.putFloat(value.y);
        bb.putFloat(value.c11);
        bb.putFloat(value.c12);
        bb.putFloat(value.c21);
        bb.putFloat(value.c22);
    }

}
