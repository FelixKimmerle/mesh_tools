#pragma once
#include <vulkan/vulkan.h>
#include "imgui.h"
#include "imgui_impl_vulkan.h"
#include <vector>
#include <fstream>
#include <stdexcept>
#include <cstring>
#include "Camera.hpp"

struct Vertex {
    float pos[3];
    float color[3];
};

struct RenderMesh {
    VkBuffer vertexBuffer;
    VkDeviceMemory vertexMemory;
    VkBuffer indexBuffer;
    VkDeviceMemory indexMemory;
    uint32_t indexCount;
};

class ViewportRenderer {
public:
    void Init(VkPhysicalDevice pdev, VkDevice dev) {
        physicalDevice = pdev;
        device = dev;
        
        // 1. MSAA Color Attachment
        VkAttachmentDescription colorAttachment{};
        colorAttachment.format = VK_FORMAT_R8G8B8A8_UNORM;
        colorAttachment.samples = msaaSamples;
        colorAttachment.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        colorAttachment.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE; // We only care about the resolved output
        colorAttachment.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        colorAttachment.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        colorAttachment.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        colorAttachment.finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;

        // 2. MSAA Depth Attachment
        VkAttachmentDescription depthAttachment{};
        depthAttachment.format = VK_FORMAT_D32_SFLOAT;
        depthAttachment.samples = msaaSamples;
        depthAttachment.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        depthAttachment.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        depthAttachment.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        depthAttachment.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        depthAttachment.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        depthAttachment.finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;

        // 3. Resolve Attachment (1-Sample Image for ImGui)
        VkAttachmentDescription resolveAttachment{};
        resolveAttachment.format = VK_FORMAT_R8G8B8A8_UNORM;
        resolveAttachment.samples = VK_SAMPLE_COUNT_1_BIT;
        resolveAttachment.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        resolveAttachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        resolveAttachment.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        resolveAttachment.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        resolveAttachment.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        resolveAttachment.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

        VkAttachmentReference colorAttachmentRef{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkAttachmentReference depthAttachmentRef{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
        VkAttachmentReference resolveAttachmentRef{2, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};

        VkSubpassDescription subpass{};
        subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        subpass.colorAttachmentCount = 1;
        subpass.pColorAttachments = &colorAttachmentRef;
        subpass.pDepthStencilAttachment = &depthAttachmentRef;
        subpass.pResolveAttachments = &resolveAttachmentRef; // Hardware automatically downsamples here

        VkAttachmentDescription attachments[] = {colorAttachment, depthAttachment, resolveAttachment};
        VkRenderPassCreateInfo renderPassInfo{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
        renderPassInfo.attachmentCount = 3;
        renderPassInfo.pAttachments = attachments;
        renderPassInfo.subpassCount = 1;
        renderPassInfo.pSubpasses = &subpass;
        vkCreateRenderPass(device, &renderPassInfo, nullptr, &renderPass);

        // Vertex Input State
        VkVertexInputBindingDescription bindingDescription{0, sizeof(Vertex), VK_VERTEX_INPUT_RATE_VERTEX};
        VkVertexInputAttributeDescription attributeDescriptions[2]{};
        attributeDescriptions[0].binding = 0; attributeDescriptions[0].location = 0;
        attributeDescriptions[0].format = VK_FORMAT_R32G32B32_SFLOAT; attributeDescriptions[0].offset = offsetof(Vertex, pos);
        attributeDescriptions[1].binding = 0; attributeDescriptions[1].location = 1;
        attributeDescriptions[1].format = VK_FORMAT_R32G32B32_SFLOAT; attributeDescriptions[1].offset = offsetof(Vertex, color);

        // Pipeline Layout
        VkPushConstantRange pushConstantRange{};
        pushConstantRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
        pushConstantRange.offset = 0; pushConstantRange.size = sizeof(float) * 16;
        VkPipelineLayoutCreateInfo pipelineLayoutInfo{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        pipelineLayoutInfo.pushConstantRangeCount = 1;
        pipelineLayoutInfo.pPushConstantRanges = &pushConstantRange;
        vkCreatePipelineLayout(device, &pipelineLayoutInfo, nullptr, &pipelineLayout);

        // Create Pipeline
        auto vertCode = ReadFile("mesh.vert.spv");
        auto fragCode = ReadFile("mesh.frag.spv");
        VkShaderModule vertModule = CreateShaderModule(vertCode);
        VkShaderModule fragModule = CreateShaderModule(fragCode);

        VkPipelineShaderStageCreateInfo shaderStages[] = {
            {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_VERTEX_BIT, vertModule, "main", nullptr},
            {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_FRAGMENT_BIT, fragModule, "main", nullptr}
        };

        VkPipelineVertexInputStateCreateInfo vertexInputInfo{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
        vertexInputInfo.vertexBindingDescriptionCount = 1; vertexInputInfo.pVertexBindingDescriptions = &bindingDescription;
        vertexInputInfo.vertexAttributeDescriptionCount = 2; vertexInputInfo.pVertexAttributeDescriptions = attributeDescriptions;
        VkPipelineInputAssemblyStateCreateInfo inputAssembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
        inputAssembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        VkPipelineViewportStateCreateInfo viewportState{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
        viewportState.viewportCount = 1; viewportState.scissorCount = 1;

        VkPipelineRasterizationStateCreateInfo rasterizer{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
        rasterizer.polygonMode = VK_POLYGON_MODE_FILL; rasterizer.lineWidth = 1.0f;
        rasterizer.cullMode = VK_CULL_MODE_NONE; // Culling off for safe mesh loading
        rasterizer.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;

        // MSAA Enabled in Pipeline
        VkPipelineMultisampleStateCreateInfo multisampling{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
        multisampling.rasterizationSamples = msaaSamples; // 4x MSAA

        VkPipelineDepthStencilStateCreateInfo depthStencil{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
        depthStencil.depthTestEnable = VK_TRUE; depthStencil.depthWriteEnable = VK_TRUE;
        depthStencil.depthCompareOp = VK_COMPARE_OP_LESS;

        VkPipelineColorBlendAttachmentState colorBlendAttachment{};
        colorBlendAttachment.colorWriteMask = 0xF;
        VkPipelineColorBlendStateCreateInfo colorBlending{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
        colorBlending.attachmentCount = 1; colorBlending.pAttachments = &colorBlendAttachment;

        VkDynamicState dynamicStates[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo dynamicState{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
        dynamicState.dynamicStateCount = 2; dynamicState.pDynamicStates = dynamicStates;

        VkGraphicsPipelineCreateInfo pipelineInfo{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
        pipelineInfo.stageCount = 2; pipelineInfo.pStages = shaderStages;
        pipelineInfo.pVertexInputState = &vertexInputInfo; pipelineInfo.pInputAssemblyState = &inputAssembly;
        pipelineInfo.pViewportState = &viewportState; pipelineInfo.pRasterizationState = &rasterizer;
        pipelineInfo.pMultisampleState = &multisampling; pipelineInfo.pDepthStencilState = &depthStencil;
        pipelineInfo.pColorBlendState = &colorBlending; pipelineInfo.pDynamicState = &dynamicState;
        pipelineInfo.layout = pipelineLayout; pipelineInfo.renderPass = renderPass;
        vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &pipelineInfo, nullptr, &pipeline);

        vkDestroyShaderModule(device, fragModule, nullptr);
        vkDestroyShaderModule(device, vertModule, nullptr);

        // ImGui Sampler
        VkSamplerCreateInfo samplerInfo{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
        samplerInfo.magFilter = VK_FILTER_LINEAR; samplerInfo.minFilter = VK_FILTER_LINEAR;
        samplerInfo.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR; samplerInfo.maxAnisotropy = 1.0f;
        vkCreateSampler(device, &samplerInfo, nullptr, &sampler);

        CreateTestMeshes();
    }

    void Resize(uint32_t w, uint32_t h) {
        if (w == width && h == height) return;
        width = w; height = h;

        vkDeviceWaitIdle(device);
        CleanupImage();
        VkMemoryRequirements memReqs;
        VkMemoryAllocateInfo allocInfo{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};

        // 1. Create MSAA Color Target
        VkImageCreateInfo msaaInfo{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
        msaaInfo.imageType = VK_IMAGE_TYPE_2D;
        msaaInfo.extent.width = width; msaaInfo.extent.height = height; msaaInfo.extent.depth = 1;
        msaaInfo.mipLevels = 1; msaaInfo.arrayLayers = 1;
        msaaInfo.format = VK_FORMAT_R8G8B8A8_UNORM; msaaInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
        msaaInfo.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
        msaaInfo.samples = msaaSamples;
        vkCreateImage(device, &msaaInfo, nullptr, &msaaImage);

        vkGetImageMemoryRequirements(device, msaaImage, &memReqs);
        allocInfo.allocationSize = memReqs.size;
        allocInfo.memoryTypeIndex = FindMemoryType(memReqs.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        vkAllocateMemory(device, &allocInfo, nullptr, &msaaMemory);
        vkBindImageMemory(device, msaaImage, msaaMemory, 0);

        VkImageViewCreateInfo msaaViewInfo{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        msaaViewInfo.image = msaaImage; msaaViewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
        msaaViewInfo.format = VK_FORMAT_R8G8B8A8_UNORM;
        msaaViewInfo.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        msaaViewInfo.subresourceRange.levelCount = 1; msaaViewInfo.subresourceRange.layerCount = 1;
        vkCreateImageView(device, &msaaViewInfo, nullptr, &msaaImageView);

        // 2. Create MSAA Depth Target
        VkImageCreateInfo depthInfo = msaaInfo;
        depthInfo.format = VK_FORMAT_D32_SFLOAT;
        depthInfo.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
        vkCreateImage(device, &depthInfo, nullptr, &depthImage);

        vkGetImageMemoryRequirements(device, depthImage, &memReqs);
        allocInfo.allocationSize = memReqs.size;
        allocInfo.memoryTypeIndex = FindMemoryType(memReqs.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        vkAllocateMemory(device, &allocInfo, nullptr, &depthMemory);
        vkBindImageMemory(device, depthImage, depthMemory, 0);

        VkImageViewCreateInfo depthViewInfo = msaaViewInfo;
        depthViewInfo.image = depthImage; depthViewInfo.format = VK_FORMAT_D32_SFLOAT;
        depthViewInfo.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
        vkCreateImageView(device, &depthViewInfo, nullptr, &depthImageView);

        // 3. Create Resolve Target (1-Sample Image for ImGui)
        VkImageCreateInfo resolveInfo = msaaInfo;
        resolveInfo.samples = VK_SAMPLE_COUNT_1_BIT;
        resolveInfo.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        vkCreateImage(device, &resolveInfo, nullptr, &image);

        vkGetImageMemoryRequirements(device, image, &memReqs);
        allocInfo.allocationSize = memReqs.size;
        allocInfo.memoryTypeIndex = FindMemoryType(memReqs.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        vkAllocateMemory(device, &allocInfo, nullptr, &memory);
        vkBindImageMemory(device, image, memory, 0);

        VkImageViewCreateInfo resolveViewInfo = msaaViewInfo;
        resolveViewInfo.image = image;
        vkCreateImageView(device, &resolveViewInfo, nullptr, &imageView);

        // Framebuffer with all 3 attachments
        VkImageView attachments[] = {msaaImageView, depthImageView, imageView};
        VkFramebufferCreateInfo fbInfo{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        fbInfo.renderPass = renderPass; fbInfo.attachmentCount = 3;
        fbInfo.pAttachments = attachments;
        fbInfo.width = width; fbInfo.height = height; fbInfo.layers = 1;
        vkCreateFramebuffer(device, &fbInfo, nullptr, &framebuffer);

        // Bind the Resolved image to ImGui
        textureID = ImGui_ImplVulkan_AddTexture(sampler, imageView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    }

    void RecordCommands(VkCommandBuffer cb) {
        if (!framebuffer || width == 0 || height == 0) return;

        VkRenderPassBeginInfo renderPassInfo{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        renderPassInfo.renderPass = renderPass;
        renderPassInfo.framebuffer = framebuffer;
        renderPassInfo.renderArea.extent = {width, height};
        
        // 3 Clear Values for 3 Attachments
        VkClearValue clearValues[3]{};
        clearValues[0].color = {{0.05f, 0.05f, 0.05f, 1.0f}}; // MSAA Color
        clearValues[1].depthStencil = {1.0f, 0};              // MSAA Depth
        clearValues[2].color = {{0.05f, 0.05f, 0.05f, 1.0f}}; // Resolve Color
        renderPassInfo.clearValueCount = 3;
        renderPassInfo.pClearValues = clearValues;

        vkCmdBeginRenderPass(cb, &renderPassInfo, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);

        VkViewport viewport{0.0f, 0.0f, (float)width, (float)height, 0.0f, 1.0f};
        vkCmdSetViewport(cb, 0, 1, &viewport);
        VkRect2D scissor{{0, 0}, {width, height}};
        vkCmdSetScissor(cb, 0, 1, &scissor);

        float aspect = (float)width / (float)height;
        Eigen::Matrix4f viewProj = camera.GetViewProjectionMatrix(aspect);

        Eigen::Matrix4f cubeModel = Eigen::Matrix4f::Identity();
        cubeModel(0,3) = -1.0f;
        Eigen::Matrix4f cubeMvp = viewProj * cubeModel;
        
        vkCmdPushConstants(cb, pipelineLayout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(float)*16, cubeMvp.data());
        VkDeviceSize offsets[] = {0};
        vkCmdBindVertexBuffers(cb, 0, 1, &cubeMesh.vertexBuffer, offsets);
        vkCmdBindIndexBuffer(cb, cubeMesh.indexBuffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cb, cubeMesh.indexCount, 1, 0, 0, 0);

        Eigen::Matrix4f tetModel = Eigen::Matrix4f::Identity();
        tetModel(0,3) = 1.0f;
        Eigen::Matrix4f tetMvp = viewProj * tetModel;

        vkCmdPushConstants(cb, pipelineLayout, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(float)*16, tetMvp.data());
        vkCmdBindVertexBuffers(cb, 0, 1, &tetMesh.vertexBuffer, offsets);
        vkCmdBindIndexBuffer(cb, tetMesh.indexBuffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cb, tetMesh.indexCount, 1, 0, 0, 0);

        vkCmdEndRenderPass(cb);
    }

    ImTextureID GetTextureID() const { return reinterpret_cast<ImTextureID>(textureID); }
    Camera camera;

private:
    VkPhysicalDevice physicalDevice;
    VkDevice device;
    VkRenderPass renderPass;
    VkPipelineLayout pipelineLayout;
    VkPipeline pipeline;
    VkSampler sampler;
    uint32_t width = 0, height = 0;

    // Added 4x MSAA Settings
    VkSampleCountFlagBits msaaSamples = VK_SAMPLE_COUNT_4_BIT;

    VkImage msaaImage = VK_NULL_HANDLE;
    VkDeviceMemory msaaMemory = VK_NULL_HANDLE;
    VkImageView msaaImageView = VK_NULL_HANDLE;

    VkImage depthImage = VK_NULL_HANDLE;
    VkDeviceMemory depthMemory = VK_NULL_HANDLE;
    VkImageView depthImageView = VK_NULL_HANDLE;

    VkImage image = VK_NULL_HANDLE; // The Resolved 1-Sample ImGui Target
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkImageView imageView = VK_NULL_HANDLE;
    
    VkFramebuffer framebuffer = VK_NULL_HANDLE;
    VkDescriptorSet textureID = VK_NULL_HANDLE;

    RenderMesh cubeMesh;
    RenderMesh tetMesh;

    void CleanupImage() {
        if (textureID) ImGui_ImplVulkan_RemoveTexture(textureID);
        if (framebuffer) vkDestroyFramebuffer(device, framebuffer, nullptr);
        
        if (msaaImageView) vkDestroyImageView(device, msaaImageView, nullptr);
        if (msaaImage) vkDestroyImage(device, msaaImage, nullptr);
        if (msaaMemory) vkFreeMemory(device, msaaMemory, nullptr);

        if (imageView) vkDestroyImageView(device, imageView, nullptr);
        if (image) vkDestroyImage(device, image, nullptr);
        if (memory) vkFreeMemory(device, memory, nullptr);
        
        if (depthImageView) vkDestroyImageView(device, depthImageView, nullptr);
        if (depthImage) vkDestroyImage(device, depthImage, nullptr);
        if (depthMemory) vkFreeMemory(device, depthMemory, nullptr);
    }

    uint32_t FindMemoryType(uint32_t typeFilter, VkMemoryPropertyFlags properties) {
        VkPhysicalDeviceMemoryProperties memProperties;
        vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memProperties);
        for (uint32_t i = 0; i < memProperties.memoryTypeCount; i++) {
            if ((typeFilter & (1 << i)) && (memProperties.memoryTypes[i].propertyFlags & properties) == properties)
                return i;
        }
        throw std::runtime_error("failed to find memory type");
    }

    RenderMesh CreateMesh(const std::vector<Vertex>& vertices, const std::vector<uint32_t>& indices) {
        RenderMesh mesh;
        mesh.indexCount = static_cast<uint32_t>(indices.size());

        VkDeviceSize vSize = sizeof(vertices[0]) * vertices.size();
        VkDeviceSize iSize = sizeof(indices[0]) * indices.size();

        VkBufferCreateInfo vInfo{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
        vInfo.size = vSize; vInfo.usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT;
        vkCreateBuffer(device, &vInfo, nullptr, &mesh.vertexBuffer);
        
        VkMemoryRequirements vReq; vkGetBufferMemoryRequirements(device, mesh.vertexBuffer, &vReq);
        VkMemoryAllocateInfo vAlloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        vAlloc.allocationSize = vReq.size;
        vAlloc.memoryTypeIndex = FindMemoryType(vReq.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        vkAllocateMemory(device, &vAlloc, nullptr, &mesh.vertexMemory);
        vkBindBufferMemory(device, mesh.vertexBuffer, mesh.vertexMemory, 0);

        void* vData; vkMapMemory(device, mesh.vertexMemory, 0, vSize, 0, &vData);
        memcpy(vData, vertices.data(), (size_t)vSize);
        vkUnmapMemory(device, mesh.vertexMemory);

        VkBufferCreateInfo iInfo{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
        iInfo.size = iSize; iInfo.usage = VK_BUFFER_USAGE_INDEX_BUFFER_BIT;
        vkCreateBuffer(device, &iInfo, nullptr, &mesh.indexBuffer);

        VkMemoryRequirements iReq; vkGetBufferMemoryRequirements(device, mesh.indexBuffer, &iReq);
        VkMemoryAllocateInfo iAlloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        iAlloc.allocationSize = iReq.size;
        iAlloc.memoryTypeIndex = FindMemoryType(iReq.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        vkAllocateMemory(device, &iAlloc, nullptr, &mesh.indexMemory);
        vkBindBufferMemory(device, mesh.indexBuffer, mesh.indexMemory, 0);

        void* iData; vkMapMemory(device, mesh.indexMemory, 0, iSize, 0, &iData);
        memcpy(iData, indices.data(), (size_t)iSize);
        vkUnmapMemory(device, mesh.indexMemory);

        return mesh;
    }

    void CreateTestMeshes() {
        std::vector<Vertex> cubeV = {
            {{-0.5f,-0.5f,-0.5f}, {1,0,0}}, {{ 0.5f,-0.5f,-0.5f}, {0,1,0}},
            {{ 0.5f, 0.5f,-0.5f}, {0,0,1}}, {{-0.5f, 0.5f,-0.5f}, {1,1,0}},
            {{-0.5f,-0.5f, 0.5f}, {1,0,1}}, {{ 0.5f,-0.5f, 0.5f}, {0,1,1}},
            {{ 0.5f, 0.5f, 0.5f}, {1,1,1}}, {{-0.5f, 0.5f, 0.5f}, {0.5,0.5,0.5}}
        };
        std::vector<uint32_t> cubeI = {
            0,1,2, 2,3,0, 4,5,6, 6,7,4, 0,4,7, 7,3,0, 1,5,6, 6,2,1, 0,1,5, 5,4,0, 3,2,6, 6,7,3
        };
        cubeMesh = CreateMesh(cubeV, cubeI);

        std::vector<Vertex> tetV = {
            {{ 0.0f, -0.5f,  0.0f}, {1,0,0}},
            {{-0.5f,  0.5f, -0.5f}, {0,1,0}},
            {{ 0.5f,  0.5f, -0.5f}, {0,0,1}},
            {{ 0.0f,  0.5f,  0.5f}, {1,1,0}}
        };
        std::vector<uint32_t> tetI = {0,1,2, 0,2,3, 0,3,1, 1,3,2};
        tetMesh = CreateMesh(tetV, tetI);
    }

    static std::vector<char> ReadFile(const std::string& filename) {
        std::ifstream file(filename, std::ios::ate | std::ios::binary);
        if (!file.is_open()) throw std::runtime_error("failed to open file: " + filename);
        size_t fileSize = (size_t)file.tellg();
        std::vector<char> buffer(fileSize);
        file.seekg(0); file.read(buffer.data(), fileSize); file.close();
        return buffer;
    }

    VkShaderModule CreateShaderModule(const std::vector<char>& code) {
        VkShaderModuleCreateInfo createInfo{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
        createInfo.codeSize = code.size();
        createInfo.pCode = reinterpret_cast<const uint32_t*>(code.data());
        VkShaderModule shaderModule;
        vkCreateShaderModule(device, &createInfo, nullptr, &shaderModule);
        return shaderModule;
    }
};