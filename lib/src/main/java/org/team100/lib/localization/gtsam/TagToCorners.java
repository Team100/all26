package org.team100.lib.localization.gtsam;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.network.Blip;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

public class TagToCorners {
    private final FieldTagMap m_layout;

    public TagToCorners(FieldTagMap layout) {
        m_layout = layout;
    }

    /** Return all correspondences for this frame. */
    public List<Correspondence> convert(Camera camera, Blip[] blips) {
        Transform3d offset = Offset.get(camera).offset();

        List<Correspondence> corners = new ArrayList<>();
        for (Blip blip : blips) {
            double blipTimeSec = (double) blip.timestamp / 1e6;
            int id = blip.id;
            Translation2d[] pixels = blip.pixels();

            Optional<FieldTag100> tagOpt = m_layout.getTag(id);
            if (tagOpt.isEmpty()) {
                // this happens for calibration tags.
                continue;
            }
            FieldTag100 tag = tagOpt.get();
            Translation3d[] landmarks = tag.corners();

            corners.add(new Correspondence(
                    blipTimeSec,
                    tag,
                    landmarks,
                    pixels,
                    offset));
        }
        return corners;
    }

}
