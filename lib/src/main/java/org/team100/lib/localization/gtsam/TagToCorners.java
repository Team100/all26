package org.team100.lib.localization.gtsam;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.team100.lib.camera.Camera;
import org.team100.lib.camera.Offset;
import org.team100.lib.localization.map.FieldTag100;
import org.team100.lib.localization.map.FieldTagMap;
import org.team100.lib.localization.network.Blip;
import org.team100.lib.localization.network.Fix;
import org.wpilib.math.geometry.Transform3d;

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
            int id = blip.getId();
            Fix[] all = blip.all();

            Optional<FieldTag100> tagOpt = m_layout.getTag(id);
            if (tagOpt.isEmpty()) {
                // this happens for calibration tags.
                continue;
            }
            FieldTag100 tag = tagOpt.get();

            corners.add(new Correspondence(
                    tag,
                    all,
                    offset));
        }
        return corners;
    }

}
