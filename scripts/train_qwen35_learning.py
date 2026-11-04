import unsloth
import torch

from unsloth import FastVisionModel

MODEL_NAME = "unsloth/Qwen3.5-2B"
def count_parameters(model):
    total = sum(p.numel() for p in model.parameters())
    trainable = sum(p.numel() for p in model.parameters() if p.requires_grad)
    percentage = trainable / total * 100.0
    print(f"Total parameters: {total:,}")
    print(f"Trainable parameters: {trainable:,}")
    print(f"Trainable percentage: {percentage:.4f}%")


def main():
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable")
    gpu = torch.cuda.get_device_properties(0)
    print(f'GPU: {gpu.name}')
    print(f'VRAM GiB: {gpu.total_memory / 1024**3}')

    # Load model
    model, processor = FastVisionModel.from_pretrained(
        model_name=MODEL_NAME,
        load_in_4bit=False,
        dtype=torch.bfloat16,
        use_gradient_checkpointing='unsloth'
    )
    print(f'Model loaded successfully: {MODEL_NAME}')
    model = FastVisionModel.get_peft_model(
        model,
        finetune_vision_layers=False, # Don't train image encoder weight
        finetune_language_layers=True, 
        finetune_attention_modules=True,
        finetune_mlp_modules=False, # Skip mlp adapter
        r=8, # Small adapter rank
        lora_alpha=8, # LoRA scalling factor
        lora_dropout=0, # No dropout
        bias="none",
        random_state=3407,
    )
    count_parameters(model)
    # trainable_names = [
    #     name
    #     for name, param in model.named_parameters()
    #     if param.requires_grad
    # ]

    # frozen_names = [
    #     name
    #     for name, param in model.named_parameters()
    #     if not param.requires_grad
    # ]

    # print("Trainable tensor example:")
    # print(trainable_names[0])

    # print("Frozen tensor example:")
    # print(frozen_names[0])


if __name__ == "__main__":
    main()