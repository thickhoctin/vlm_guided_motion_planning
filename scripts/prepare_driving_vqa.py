import json
from pathlib import Path
from PIL import Image

DATA_DIR = Path("data/driving_vqa")
TRAIN_JSON = DATA_DIR / "train.json"


def load_annotations(path: Path):
    if not path.is_file():
        raise FileNotFoundError(path)

    with path.open("r", encoding="utf-8") as file:
        data = json.load(file)
    return data

def load_image(path: Path, max_size: int = 384):
    if not path.is_file():
        raise FileNotFoundError(path)
    with Image.open(path) as image:
        rgb_image = image.convert("RGB")
        rgb_image.thumbnail((max_size, max_size))

def convert_to_conversation(image, question: str, choices: dict, correct_keys : list, explaination: str):
    options = "\n".join(
        f'{letter}. {answer}'
        for letter, answer in choices.items()
    )
    prompt = (
    "Analyze the driving scene and answer the question.\n"
    "Use the visible evidence. Do not invent objects.\n\n"
    f"Question: {question}\n"
    f"Options:\n{options}\n"
    )
    correct_answers = "\n".join(
        f'{key}. {choices[key]}'
        for key in correct_keys
    )
    response = (f'Correct answers:\n{correct_answers}\n'
                f'Explaination: {explaination}')
    conversation = [
        {
            "role": "user",
            "content" : [
                {"type" : "image", "image" : image},
                {"type" : "text", "text": prompt}
            ],
        },
        {
            "role": "assistant",
            "content" : [{"type": "text", "text": response}]
        }
    ]
    return {"messages": conversation}


def main():
    raw_data = load_annotations(TRAIN_JSON)
    print("Top-level type: ", type(raw_data).__name__)
    if isinstance(raw_data, list):
        print("Number of records:", len(raw_data))
        first_record = raw_data[0]
    elif isinstance(raw_data, dict):
        print("Number of top-level keys:", len(raw_data))
        print("First 10 keys:", list(raw_data.keys())[:10])

        first_key = next(iter(raw_data))
        first_record = raw_data[first_key]
    print("First value type:", type(first_record).__name__)
    if isinstance(first_record, dict):
        print("Record fields:", list(first_record.keys()))
    # print(
    #     json.dumps(first_record, indent=2, ensure_ascii=False)[:2500]
    # )

if __name__ == "__main__":
    main()