package photogrammetry.colmap;

import photogrammetry.config.PipelineConfig;
import photogrammetry.process.CommandRunner;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.List;

public class ColmapPipeline {

    private final PipelineConfig cfg;

    public ColmapPipeline(PipelineConfig cfg) {
        this.cfg = cfg;
    }

    public void runAll() throws IOException, InterruptedException {
        Files.createDirectories(cfg.sparseDir);
        Files.createDirectories(cfg.denseDir);
        Files.createDirectories(cfg.meshDir);

    featureExtraction();
    featureMatching();
    mapping();
    exportSparsePointCloud();
    undistortImages();
        patchMatchStereo();
        stereoFusion();
        poissonMeshing();
        //textureMesh();
    }

    private void featureExtraction() throws IOException, InterruptedException {
        List<String> cmd = List.of(
                cfg.colmapPath,
                "feature_extractor",
                "--database_path", cfg.colmapDbPath.toString(),
                "--image_path", cfg.superResolutionFramesDir.toString(),
                "--ImageReader.camera_model", cfg.cameraModel,
                "--ImageReader.single_camera", "1",
                "--FeatureExtraction.use_gpu", cfg.useGpu ? "1" : "0",
                "--FeatureExtraction.max_image_size", String.valueOf(cfg.maxImageSize)
        );
        CommandRunner.run(cmd, new File("."));
    }

    private void featureMatching() throws IOException, InterruptedException {
        List<String> cmd = List.of(
                cfg.colmapPath,
                //"sequential_matcher",
                "exhaustive_matcher",
                "--database_path", cfg.colmapDbPath.toString(),
                "--FeatureMatching.use_gpu", cfg.useGpu ? "1" : "0"
        );
        CommandRunner.run(cmd, new File("."));
    }

    private void mapping() throws IOException, InterruptedException {
        Files.createDirectories(cfg.sparseDir.resolve("0"));

        List<String> cmd = List.of(
                cfg.colmapPath,
                "mapper",
                "--database_path", cfg.colmapDbPath.toString(),
                "--image_path", cfg.superResolutionFramesDir.toString(),
                "--output_path", cfg.sparseDir.toString()
        );
        CommandRunner.run(cmd, new File("."));
    }

    private void exportSparsePointCloud() throws IOException, InterruptedException {
        List<String> cmd = List.of(
                cfg.colmapPath,
                "model_converter",
                "--input_path", cfg.sparseDir.resolve("0").toString(),
                "--output_path", cfg.sparseDir.resolve("sparse.ply").toString(),
                "--output_type", "PLY"
        );
        CommandRunner.run(cmd, new File("."));
    }
    
    private void undistortImages() throws IOException, InterruptedException {
        List<String> cmd = List.of(
                cfg.colmapPath,
                "image_undistorter",
                "--image_path", cfg.superResolutionFramesDir.toString(),
                "--input_path", cfg.sparseDir.resolve("0").toString(),
                "--output_path", cfg.denseDir.toString(),
                "--output_type", "COLMAP"
        );
        CommandRunner.run(cmd, new File("."));
    }

    private void patchMatchStereo() throws IOException, InterruptedException {
        List<String> cmd = List.of(
                cfg.colmapPath,
                "patch_match_stereo",
                "--workspace_path", cfg.denseDir.toString(),
                "--workspace_format", "COLMAP",
                "--PatchMatchStereo.geom_consistency", "1",
                "--PatchMatchStereo.filter", "1",
                "--PatchMatchStereo.max_image_size", "1600",
                "--PatchMatchStereo.window_radius", "4",
                "--PatchMatchStereo.num_iterations", "3",
                "--PatchMatchStereo.num_samples", "10",
                "--log_target", "stdout"
        );
        CommandRunner.run(cmd, new File("."));
    }

    private void stereoFusion() throws IOException, InterruptedException {
        List<String> cmd = List.of(
                cfg.colmapPath,
                "stereo_fusion",
                "--workspace_path", cfg.denseDir.toString(),
                "--workspace_format", "COLMAP",
                "--input_type", "photometric",
                "--output_path", cfg.denseDir.resolve("fused.ply").toString(),
                "--log_target", "stdout"
        );
        CommandRunner.run(cmd, new File("."));
    }

    private void poissonMeshing() throws IOException, InterruptedException {
        List<String> cmd = List.of(
                cfg.colmapPath,
                "poisson_mesher",
                "--input_path", cfg.denseDir.resolve("fused.ply").toString(),
                "--output_path", cfg.meshDir.resolve("meshed-poisson.ply").toString()
        );
        CommandRunner.run(cmd, new File("."));
    }

//    private void textureMesh() throws IOException, InterruptedException {
//        List<String> cmd = List.of(
//                cfg.colmapPath,
//                "mesh_texturer",
//                "--workspace_path", cfg.denseDir.toString(),
//                "--input_path", cfg.meshDir.resolve("meshed-poisson.ply").toString(),
//                "--output_path", cfg.meshDir.resolve("textured").toString(),
//                "--log_target", "stdout"
//        );
//        CommandRunner.run(cmd, new File("."));
//    }
}