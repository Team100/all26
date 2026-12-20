package org.team100.lib.geometry.s2;

import java.nio.ByteBuffer;

import org.wpilib.util.struct.Struct;

public class Unit3dStruct implements Struct<Unit3d> {

    @Override
    public Class<Unit3d> getTypeClass() {
        return Unit3d.class;
    }

    @Override
    public String getTypeName() {
        return "Unit3d";
    }

    @Override
    public int getSize() {
        return DOUBLE_SIZE + DOUBLE_SIZE + DOUBLE_SIZE;
    }

    @Override
    public String getSchema() {
        return "double x; double y; double z;";
    }

    @Override
    public Unit3d unpack(ByteBuffer bb) {
        double x = bb.getDouble();
        double y = bb.getDouble();
        double z = bb.getDouble();
        return new Unit3d(x, y, z);
    }

    @Override
    public void pack(ByteBuffer bb, Unit3d value) {
        bb.putDouble(value.getX());
        bb.putDouble(value.getY());
        bb.putDouble(value.getZ());
    }

}
