package org.team100.lib.network;

/** A payload with a timestamp. See SYNC.md. */
public interface Synced {
    /**
     * Server time in microseconds, including rolling-shutter correction.
     * 
     * The timestamp is synchronized using Sync, so it is assumed to be
     * exactly in sync with the real server time; there are no additional offsets.
     */
    long getTimestamp();

}
