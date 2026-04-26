package photogrammetry.openmvs;

import photogrammetry.config.PipelineConfig;
import photogrammetry.process.CommandRunner;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

public class OpenMVSPipeline {

    private final PipelineConfig cfg;

    public OpenMVSPipeline(PipelineConfig cfg) {
        this.cfg = cfg;
    }

    public void runAll() throws IOException, InterruptedException {
        Files.createDirectories(cfg.openMvsDir);

        interfaceColmap();
        try{
        densifyPointCloud();}
        catch (Exception e) {
            System.err.println("Could not to create dense point cloud");
        }
      // reconstructMesh();

        boolean refined = false;
        try {
         //   refineMesh();
            refined = true;
        } catch (Exception e) {
            System.err.println("RefineMesh failed. Continue with unrefined mesh.");
            System.err.println(e.getMessage());
        }

        // Всегда текстурируем базовый mesh
//        try {
//            textureMesh(
//                    cfg.openMvsDir.resolve("scene_dense_mesh.ply"),
//                    cfg.openMvsDir.resolve("model_texture.ply")
//            );
//        } catch (Exception e) {
//            System.err.println("TextureMesh failed on unrefined mesh.");
//        }

        // Если refined прошёл — текстурируем и refined mesh
        if (refined && Files.exists(cfg.openMvsDir.resolve("scene_dense_mesh_refine.ply"))) {
            try {
                textureMesh(
                        cfg.openMvsDir.resolve("scene_dense_mesh_refine.ply"),
                        cfg.openMvsDir.resolve("model_refined_texture.ply")
                );
            } catch (Exception e) {
                System.err.println("TextureMesh failed on refined mesh.");
                System.err.println(e.getMessage());
            }
        }

        System.out.println("=== OpenMVS DONE ===");
        System.out.println("Base mesh: " + cfg.openMvsDir.resolve("scene_dense_mesh.ply"));
        System.out.println("Refined mesh: " + cfg.openMvsDir.resolve("scene_dense_mesh_refine.ply"));
        System.out.println("Textured unrefined: " + cfg.openMvsDir.resolve("model_unrefined_texture.ply"));
    }

    private void interfaceColmap() throws IOException, InterruptedException {
        System.out.println("interfaceColmap run");

        List<String> cmd = List.of(
                exe("InterfaceCOLMAP"),
                "-i", cfg.denseDir.toString(),
                "-o", cfg.openMvsDir.resolve("scene.mvs").toString(),
                "--image-folder", cfg.denseDir.resolve("images").toString()
        );
        CommandRunner.run(cmd, new File("."));
    }

    private void densifyPointCloud() throws IOException, InterruptedException {
        System.out.println("densifyPointCloud run");

        List<String> cmd = List.of(
                exe("DensifyPointCloud"),
                "--input-file", cfg.openMvsDir.resolve("scene.mvs").toString(),
                "--working-folder", cfg.openMvsDir.toString(),
                "--output-file", cfg.openMvsDir.resolve("scene_dense.mvs").toString(),
                "--archive-type", "-1"
        );
        CommandRunner.run(cmd, new File("."));
    }

    private void reconstructMesh() throws IOException, InterruptedException {
        System.out.println("reconstructMesh run");

        List<String> cmd = List.of(
                exe("ReconstructMesh"),
                "--input-file", cfg.openMvsDir.resolve("scene_dense.mvs").toString(),
                "--working-folder", cfg.openMvsDir.toString(),
                "--output-file", cfg.openMvsDir.resolve("scene_dense_mesh.ply").toString(),
                "-v", "3"
        );
        CommandRunner.run(cmd, new File("."));
    }

    private void refineMesh() throws IOException, InterruptedException {
        System.out.println("refineMesh run");

        Path sceneFile = cfg.openMvsDir.resolve("scene_dense.mvs");
        Path meshFile = cfg.openMvsDir.resolve("scene_dense_mesh.ply");
        Path outFile = cfg.openMvsDir.resolve("scene_dense_mesh_refine.ply");

        if (!Files.exists(sceneFile)) {
            throw new IllegalStateException("Scene file not found for refine: " + sceneFile);
        }
        if (!Files.exists(meshFile)) {
            throw new IllegalStateException("Mesh file not found for refine: " + meshFile);
        }

        List<String> cmd = List.of(
                exe("RefineMesh"),
                sceneFile.toString(),
                "-m", meshFile.toString(),
                "-o", outFile.toString(),
                "--working-folder", cfg.openMvsDir.toString(),
                "--resolution-level", "0",
                "--max-face-area", "8",
                "-v", "3"
        );
        CommandRunner.run(cmd, new File("."));
    }

    private void textureMesh(Path meshFile, Path outputFile) throws IOException, InterruptedException {
        System.out.println("textureMesh run");
        Path sceneFile = cfg.openMvsDir.resolve("scene_dense.mvs");

        if (!Files.exists(sceneFile)) {
            throw new IllegalStateException("Scene file not found for texture: " + sceneFile);
        }
        if (!Files.exists(meshFile)) {
            throw new IllegalStateException("Mesh file not found for texture: " + meshFile);
        }

        List<String> cmd = List.of(
                exe("TextureMesh"),
                sceneFile.toString(),
                "--mesh-file", meshFile.toString(),
                "-o", cfg.openMvsDir.resolve("model.obj").toString(),
                "--export-type", "obj",
                "--working-folder", cfg.openMvsDir.toString(),
                "-v", "3"
        );

        CommandRunner.run(cmd, new File("."));
    }

    private String exe(String name) {
        if (cfg.openMvsBinDir == null) {
            throw new IllegalStateException("openMvsBinDir is not set");
        }
        Path exePath = cfg.openMvsBinDir.resolve(name + ".exe");
        if (!Files.exists(exePath)) {
            throw new IllegalStateException("OpenMVS executable not found: " + exePath);
        }
        return exePath.toString();
    }
}