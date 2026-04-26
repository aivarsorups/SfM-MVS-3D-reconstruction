package photogrammetry.config;

import java.nio.file.Path;

public class PipelineConfig {
    public Path videoPath;
    public Path rawFramesDir;
    public Path filteredFramesDir;
    public Path superResolutionFramesDir;

    public Path colmapDbPath;
    public Path sparseDir;
    public Path denseDir;
    public Path meshDir;

    public Path openMvsDir;
    public Path openMvsBinDir;

    public String ffmpegPath;
    public String colmapPath;

    public double targetFps;
    public double blurThreshold;
    public double duplicateThreshold;

    public int maxImageSize;
    public String cameraModel;
    public boolean useGpu;

    public static PipelineConfig createDefault(Path videoPath, Path workspace) {
        PipelineConfig cfg = new PipelineConfig();

        cfg.videoPath = videoPath;
        cfg.rawFramesDir = workspace.resolve("frames_raw");
        cfg.filteredFramesDir = workspace.resolve("frames_filtered");
        cfg.superResolutionFramesDir = workspace.resolve("frames_filtered");
        cfg.colmapDbPath = workspace.resolve("colmap.db");
        cfg.sparseDir = workspace.resolve("sparse");
        cfg.denseDir = workspace.resolve("dense");
        cfg.meshDir = workspace.resolve("mesh");

        cfg.openMvsDir = workspace.resolve("openmvs");
        return cfg;
    }
}