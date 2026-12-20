package org.team100.lib.localization.network;

import java.nio.ByteBuffer;

import org.wpilib.util.struct.Struct;

public class BlipStruct implements Struct<Blip> {

    @Override
    public Class<Blip> getTypeClass() {
        return Blip.class;
    }

    @Override
    public String getTypeName() {
        return "Blip";
    }

    @Override
    public int getSize() {
        return INT64_SIZE + INT32_SIZE
                + Fix.struct.getSize()
                + Fix.struct.getSize()
                + Fix.struct.getSize()
                + Fix.struct.getSize();
    }

    @Override
    public String getSchema() {
        return "int64 timestamp; int32 id; "
                + "Fix fix0; "
                + "Fix fix1; "
                + "Fix fix2; "
                + "Fix fix3; ";
    }

    @Override
    public Struct<?>[] getNested() {
        return new Struct<?>[] { Fix.struct };
    }

    @Override
    public Blip unpack(ByteBuffer bb) {
        long timestamp = bb.getLong();
        int id = bb.getInt();
        Fix fix0 = Fix.struct.unpack(bb);
        Fix fix1 = Fix.struct.unpack(bb);
        Fix fix2 = Fix.struct.unpack(bb);
        Fix fix3 = Fix.struct.unpack(bb);

        return new Blip(
                timestamp, id, fix0.x, fix0.y,
                fix0.c11, fix0.c12, fix0.c21, fix0.c22,
                fix1.x, fix1.y,
                fix1.c11, fix1.c12, fix1.c21, fix1.c22,
                fix2.x, fix2.y,
                fix2.c11, fix2.c12, fix2.c21, fix2.c22,
                fix3.x, fix3.y,
                fix3.c11, fix3.c12, fix3.c21, fix3.c22);
    }

    @Override
    public void pack(ByteBuffer bb, Blip value) {
        bb.putLong(value.timestamp);
        bb.putInt(value.id);
        Fix.struct.pack(bb, value.fix0);
        Fix.struct.pack(bb, value.fix1);
        Fix.struct.pack(bb, value.fix2);
        Fix.struct.pack(bb, value.fix3);
    }

}
