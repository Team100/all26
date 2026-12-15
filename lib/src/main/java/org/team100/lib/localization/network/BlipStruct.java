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
                + FLOAT_SIZE + FLOAT_SIZE
                + FLOAT_SIZE + FLOAT_SIZE + FLOAT_SIZE + FLOAT_SIZE
                + FLOAT_SIZE + FLOAT_SIZE
                + FLOAT_SIZE + FLOAT_SIZE + FLOAT_SIZE + FLOAT_SIZE
                + FLOAT_SIZE + FLOAT_SIZE
                + FLOAT_SIZE + FLOAT_SIZE + FLOAT_SIZE + FLOAT_SIZE
                + FLOAT_SIZE + FLOAT_SIZE
                + FLOAT_SIZE + FLOAT_SIZE + FLOAT_SIZE + FLOAT_SIZE;
    }

    @Override
    public String getSchema() {
        return "int64 timestamp; int32 id; "
                + "float x0; float y0; "
                + "float c011; float c012; float c021; float c022; "
                + "float x1; float y1; "
                + "float c111; float c112; float c121; float c122; "
                + "float x2; float y2; "
                + "float c211; float c212; float c221; float c222; "
                + "float x3; float y3; "
                + "float c311; float c312; float c321; float c322;";
    }

    @Override
    public Blip unpack(ByteBuffer bb) {
        long timestamp = bb.getLong();
        int id = bb.getInt();
        float x0 = bb.getFloat();
        float y0 = bb.getFloat();
        float c011 = bb.getFloat();
        float c012 = bb.getFloat();
        float c021 = bb.getFloat();
        float c022 = bb.getFloat();
        float x1 = bb.getFloat();
        float y1 = bb.getFloat();
        float c111 = bb.getFloat();
        float c112 = bb.getFloat();
        float c121 = bb.getFloat();
        float c122 = bb.getFloat();
        float x2 = bb.getFloat();
        float y2 = bb.getFloat();
        float c211 = bb.getFloat();
        float c212 = bb.getFloat();
        float c221 = bb.getFloat();
        float c222 = bb.getFloat();
        float x3 = bb.getFloat();
        float y3 = bb.getFloat();
        float c311 = bb.getFloat();
        float c312 = bb.getFloat();
        float c321 = bb.getFloat();
        float c322 = bb.getFloat();
        return new Blip(
                timestamp, id, x0, y0,
                c011, c012, c021, c022,
                x1, y1,
                c111, c112, c121, c122,
                x2, y2,
                c211, c212, c221, c222,
                x3, y3,
                c311, c312, c321, c322);
    }

    @Override
    public void pack(ByteBuffer bb, Blip value) {
        bb.putLong(value.timestamp);
        bb.putInt(value.id);
        bb.putFloat(value.x0);
        bb.putFloat(value.y0);
        bb.putFloat(value.c011);
        bb.putFloat(value.c012);
        bb.putFloat(value.c021);
        bb.putFloat(value.c022);
        bb.putFloat(value.x1);
        bb.putFloat(value.y1);
        bb.putFloat(value.c111);
        bb.putFloat(value.c112);
        bb.putFloat(value.c121);
        bb.putFloat(value.c122);
        bb.putFloat(value.x2);
        bb.putFloat(value.y2);
        bb.putFloat(value.c211);
        bb.putFloat(value.c212);
        bb.putFloat(value.c221);
        bb.putFloat(value.c222);
        bb.putFloat(value.x3);
        bb.putFloat(value.y3);
        bb.putFloat(value.c311);
        bb.putFloat(value.c312);
        bb.putFloat(value.c321);
        bb.putFloat(value.c322);
    }

}
