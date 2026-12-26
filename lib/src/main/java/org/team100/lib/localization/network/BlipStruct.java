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
        return INT32_SIZE
                + Fix.struct.getSize()
                + Fix.struct.getSize()
                + Fix.struct.getSize()
                + Fix.struct.getSize();
    }

    @Override
    public String getSchema() {
        return "int32 id; "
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
        int id = bb.getInt();
        Fix fix0 = Fix.struct.unpack(bb);
        Fix fix1 = Fix.struct.unpack(bb);
        Fix fix2 = Fix.struct.unpack(bb);
        Fix fix3 = Fix.struct.unpack(bb);
        return new Blip(id, fix0, fix1, fix2, fix3);
    }

    @Override
    public void pack(ByteBuffer bb, Blip value) {
        bb.putInt(value.getId());
        Fix.struct.pack(bb, value.getFix0());
        Fix.struct.pack(bb, value.getFix1());
        Fix.struct.pack(bb, value.getFix2());
        Fix.struct.pack(bb, value.getFix3());
    }

}
